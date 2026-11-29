// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Actuators.hpp
/// Things that act on the robot or the world: motors, joint groups,
/// grippers.
///
/// A joint is kinematics (an axis and limits); an actuator is a device that
/// drives one or several joints, or the world (suction). Each actuator is a
/// resource of the same name, reserved by skills and disabled on failure.
///
/// @par Contract
/// - Promises: while the resource of an actuator is unavailable, the robot
///   calls its @c disable before each physics step (a gripper lets go).
/// - Expects: joint names of a @ref robotik::JointGroup exist in the robot.
/// - Errors: an unknown joint name throws @c std::invalid_argument.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <span>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Robot;
class RobotRuntime;

// ****************************************************************************
/// Base class of the actuators.
///
/// An actuator is added with @c runtime.addActuator<T>(name, ...); the set
/// calls @ref bind, and the robot calls @ref disable when its resource
/// fails.
///
/// @code
/// class Buzzer final : public robotik::Actuator
/// {
/// public:
///     explicit Buzzer(std::string p_name) : Actuator(std::move(p_name)) {}
///     void disable(robotik::Robot&) override { on = false; }
///     bool on = false;
/// };
/// @endcode
// ****************************************************************************
class Actuator
{
public:

    virtual ~Actuator() = default;

    // -------------------------------------------------------------------------
    /// Resolves joints and frames once the robot is loaded.
    /// @param p_robot Robot carrying the actuator.
    /// @throws std::invalid_argument on unknown names.
    // -------------------------------------------------------------------------
    virtual void bind(Robot& /*p_robot*/)
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    /// The resource failed: switch to a safe state.
    /// @param p_robot Robot carrying the actuator.
    // -------------------------------------------------------------------------
    virtual void disable(Robot& /*p_robot*/)
    {
        /* no-op */
    }

    /// @return Actuator name, also the name of its resource.
    [[nodiscard]] std::string const& name() const
    {
        return m_name;
    }

protected:

    /// @param p_name Actuator name, unique in the world.
    explicit Actuator(std::string p_name) : m_name(std::move(p_name)) {}

private:

    /// Actuator and resource name.
    std::string m_name;
};

// ****************************************************************************
/// One rotary motor driving one revolute joint (a wheel, a pan axis).
///
/// @code
/// auto& left = runtime.addActuator<robotik::Motor>("left_motor",
///                                                    "left_wheel_joint");
/// left.spin(AngularVelocity(4.0));
/// @endcode
// ****************************************************************************
class Motor final: public Actuator
{
public:

    // -------------------------------------------------------------------------
    /// @param p_name Motor name, also its resource name.
    /// @param p_joint Name of the revolute joint it drives.
    // -------------------------------------------------------------------------
    Motor(std::string p_name, std::string p_joint);

    /// Finds the joint.
    void bind(Robot& p_robot) override;
    /// A failed motor delivers no torque.
    void disable(Robot& p_robot) override;

    /// Servos the joint to an angle.
    void moveTo(Radians p_position);
    /// Turns the joint at a speed.
    void spin(AngularVelocity p_velocity);
    /// Applies a raw torque.
    void push(Torque p_effort);
    /// Zero speed.
    void stop();

    /// @return The joint driven.
    [[nodiscard]] Revolute joint() const
    {
        return m_joint;
    }

    /// @return The measured angle.
    [[nodiscard]] Radians position() const;
    /// @return The measured speed.
    [[nodiscard]] AngularVelocity velocity() const;
    /// @return The torque of the last control step.
    [[nodiscard]] Torque effort() const;

private:

    /// Name of the joint driven.
    std::string m_joint_name;
    /// Joint resolved by @ref bind.
    Revolute m_joint;
    /// Joints of the robot, set by @ref bind.
    JointSet* m_joints = nullptr;
};

// ****************************************************************************
/// A set of joints commanded together (an arm, a head...).
///
/// Targets are given in the SI base unit of each joint (rad or m), in the
/// order of @ref joints, like an IK solution.
///
/// @code
/// auto& arm = runtime.addActuator<robotik::JointGroup>(
///     "arm", std::vector<std::string>{ "joint1", "joint2", "joint3" });
/// arm.moveTo(std::vector<double>{ 0.0, 0.4, -0.2 });
/// if (arm.reached(0.01)) { ... }
/// @endcode
// ****************************************************************************
class JointGroup final: public Actuator
{
public:

    // -------------------------------------------------------------------------
    /// @param p_name Group name, also its resource name.
    /// @param p_joints Joint names; empty takes every joint of the robot.
    // -------------------------------------------------------------------------
    JointGroup(std::string p_name, std::vector<std::string> p_joints = {});

    /// Finds the joints.
    void bind(Robot& p_robot) override;
    /// A failed group brakes where it is.
    void disable(Robot& p_robot) override;

    // -------------------------------------------------------------------------
    /// Servos every joint of the group.
    /// @param p_positions One target per joint of the group, in @ref joints
    ///   order.
    // -------------------------------------------------------------------------
    void moveTo(std::span<double const> p_positions);
    /// Servos every joint of the group where it is.
    void hold();
    /// @return True when every joint is within @p_tolerance of its target and
    ///   slower than @p_speed (see @ref JointSet::reached).
    [[nodiscard]] bool reached(double p_tolerance,
                               double p_speed = SETTLED_SPEED) const;

    /// @return The joints of the group, in command order.
    [[nodiscard]] std::span<JointId const> joints() const
    {
        return m_joints;
    }

    /// @return True when @p_joint belongs to the group.
    [[nodiscard]] bool contains(JointId p_joint) const;

private:

    /// Joint names given at construction.
    std::vector<std::string> m_names;
    /// Joints resolved by @ref bind.
    std::vector<JointId> m_joints;
    /// Joints of the robot, set by @ref bind.
    JointSet* m_set = nullptr;
};

// ****************************************************************************
/// Suction cup mounted along +Z of a link.
///
/// The command is the suction. That something is held is measured (vacuum
/// sensor on hardware, contact model in simulation, see @ref GraspModel).
/// What is held is not measured: a vacuum sensor cannot tell a red cube from
/// a blue one. The skill that took the object writes its name with
/// @ref label, because the program knows what it went to take. The label is
/// the same in simulation and on hardware. When the vacuum is lost, the label
/// is cleared. A wrong label (the cup took another object) is found by the
/// assertions of the scenario, which read the truth.
///
/// @code
/// auto* cup = robot.getActuators().first<robotik::VacuumGripper>();
/// cup->suction(true);           // the grasp model attaches what touches it
/// if (cup->holding())
///     cup->label("red_cube");   // what the program went to take
/// cup->suction(false);          // release; the label goes with the vacuum
/// @endcode
// ****************************************************************************
class VacuumGripper final: public Actuator
{
public:

    // -------------------------------------------------------------------------
    /// @param p_name Gripper name, also its resource name.
    /// @param p_link Flange link; empty uses the robot tool frame.
    /// @param p_length Flange to cup tip distance along +Z.
    // -------------------------------------------------------------------------
    VacuumGripper(std::string p_name,
                  std::string p_link = {},
                  Length p_length = Length(0.06));

    /// Checks the flange link.
    void bind(Robot& p_robot) override;
    /// A failed pump drops what it holds.
    void disable(Robot& p_robot) override;

    /// Turns the pump on (true) or off (false).
    /// @throws std::logic_error when another owner holds the gripper (see
    ///   @ref ResourceManager::checkWrite).
    void suction(bool p_on)
    {
        if (m_resources != nullptr)
        {
            m_resources->checkWrite(m_resource, name());
        }
        m_suction = p_on;
    }

    /// @return True when an object is held (measured).
    [[nodiscard]] bool holding() const
    {
        return m_holding;
    }

    // -------------------------------------------------------------------------
    /// @param p_robot Robot carrying the gripper.
    /// @return Flange pose in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose flange(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    /// @param p_robot Robot carrying the gripper.
    /// @param p_extra Distance beyond the cup, along +Z of the flange.
    /// @return Cup tip in the robot base frame, @p_extra beyond the cup.
    // -------------------------------------------------------------------------
    [[nodiscard]] Vector3 tip(Robot const& p_robot,
                              Length p_extra = Length(0.0)) const;

    /// @return True when the pump is commanded on.
    [[nodiscard]] bool suction() const
    {
        return m_suction;
    }

    // -------------------------------------------------------------------------
    /// Names the object held, as the program knows it (see the class
    /// comment). Call it after @ref holding becomes true.
    /// @param p_object Name of the object, as in the beliefs.
    // -------------------------------------------------------------------------
    void label(std::string p_object)
    {
        m_label = std::move(p_object);
    }

    /// @return Name given by @ref label, or empty when nothing is held or
    ///   the program did not say what it took.
    [[nodiscard]] std::string const& label() const
    {
        return m_label;
    }

    /// @return The flange link; empty for the robot tool frame.
    [[nodiscard]] std::string const& link() const
    {
        return m_link;
    }

    /// @return The flange to cup tip distance.
    [[nodiscard]] Length length() const
    {
        return m_length;
    }

private:

    // The runtime writes the measured vacuum (RobotRuntime::measureHolding).
    friend class RobotRuntime;

    // -------------------------------------------------------------------------
    /// Writes the measured vacuum. Losing the vacuum clears the @ref label.
    /// @param p_holding True when an object is held.
    // -------------------------------------------------------------------------
    void measureHolding(bool p_holding)
    {
        if (m_holding && !p_holding)
        {
            m_label.clear();
        }
        m_holding = p_holding;
    }

    /// Flange link; empty for the tool frame.
    std::string m_link;
    /// Flange to cup tip distance.
    Length m_length;
    /// Pump commanded on.
    bool m_suction = false;
    /// Manager of the resource of the gripper, set by @ref bind.
    ResourceManager const* m_resources = nullptr;
    /// Resource of the gripper.
    ResourceId m_resource = NO_RESOURCE;
    /// Vacuum measured.
    bool m_holding = false;
    /// What the program says it holds.
    std::string m_label;
};

// ****************************************************************************
/// A loudspeaker: the robot says a sentence.
///
/// Why: a reception robot greets and answers. How: a skill calls @ref say;
/// in a simulation the mission puts the sentence in the list of what was
/// said, as for the actors of the story, so that `(said robot hello)` can
/// start an event and a microphone can hear it. On a robot, a text to
/// speech engine (Piper) reads @ref takeSaid. The speaker is busy while
/// the words last, at 2.5 words a second.
///
/// @code
/// auto* voice = p_context.robot.getActuators().first<robotik::Speaker>();
/// if (!voice->isSpeaking(p_context.time))
///     voice->say("hello", "Hello, can I help you?", "woman", p_context.time);
/// @endcode
// ****************************************************************************
class Speaker final: public Actuator
{
public:

    // ************************************************************************
    /// A sentence to say.
    // ************************************************************************
    struct Sentence
    {
        /// When it starts.
        Seconds time{ 0.0 };
        /// Id of the sentence, for @c (said robot id).
        std::string id;
        /// The words.
        std::string text;
        /// Whom it is said to, or empty.
        std::string to;
    };

    /// Words said in one second.
    static constexpr double WORDS_PER_SECOND = 2.5;

    /// @param p_name Speaker name, also its resource name.
    explicit Speaker(std::string p_name) : Actuator(std::move(p_name)) {}

    // -------------------------------------------------------------------------
    /// Says a sentence: the speaker is busy for the time of its words (one
    /// second at least).
    /// @param p_id Id of the sentence.
    /// @param p_text The words.
    /// @param p_to Whom it is said to, or empty.
    /// @param p_now Clock of the robot.
    // -------------------------------------------------------------------------
    void say(std::string p_id, std::string p_text, std::string p_to, Seconds p_now);

    // -------------------------------------------------------------------------
    /// @param p_now Clock of the robot.
    /// @return True while the words of the last sentence last.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isSpeaking(Seconds p_now) const
    {
        return p_now < m_until;
    }

    // -------------------------------------------------------------------------
    /// Gives the sentences said since the last call, and forgets them (the
    /// mission or the text to speech engine reads them).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Sentence> takeSaid()
    {
        return std::exchange(m_pending, {});
    }

    /// Stops the words at once.
    void disable(Robot& /*p_robot*/) override
    {
        m_until = Seconds(0.0);
        m_pending.clear();
    }

private:

    /// Sentences not read yet.
    std::vector<Sentence> m_pending;
    /// End of the words of the last sentence.
    Seconds m_until{ 0.0 };
};

} // namespace robotik
