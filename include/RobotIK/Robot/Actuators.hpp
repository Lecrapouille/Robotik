// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Actuators.hpp
//! Describes the devices that act: motors, groups of joints, suction cups and
//! speakers.
//!
//! A joint is geometry (an axis and limits); an actuator is a device that
//! drives one or several joints, or acts on the world (suction, sound).
//! Each actuator is a resource of the same name: a skill reserves it before
//! it commands it, and a fault on that name puts it in a safe state.
//!
//! @par Contract
//! - Promises: while the resource of an actuator is unavailable, the robot
//!   calls its @c disable before each physics step (a gripper lets go).
//! - Expects: the joint names of a @ref robotik::JointGroup exist in the
//!   robot.
//! - Errors: an unknown joint name throws @c std::invalid_argument; a
//!   command to an actuator that another skill holds throws
//!   @c std::logic_error.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <functional>
#include <map>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Robot;
class RobotRuntime;
template <typename Base>
class DeviceSet;

// ****************************************************************************
//! Base class of the actuators.
//!
//! Why: the robot must put every actuator in a safe state when its resource
//! fails, whatever the actuator is. So each actuator says how with
//! @ref disable.
//!
//! How: @c runtime.addActuator<T>(name, ...) builds the actuator, declares
//! its resource, then calls @ref bind. The robot calls @ref disable before
//! each step while the resource is failed.
//!
//! @code
//! class Buzzer final : public robotik::Actuator
//! {
//! public:
//!     explicit Buzzer(std::string p_name) : Actuator(std::move(p_name)) {}
//!     void disable(robotik::Robot&) noexcept override { on = false; }
//!     bool on = false;
//! };
//! @endcode
// ****************************************************************************
class Actuator
{
    // Gives the actuator its resource, before bind.
    friend class DeviceSet<Actuator>;

public:

    virtual ~Actuator() = default;

    // -------------------------------------------------------------------------
    //! Finds the joints and the links of the actuator, once the robot is
    //! loaded (setup, not the cycle). Does nothing by default. It does not
    //! throw: a name it does not find is its failure, which the robot gives
    //! to the code that added the actuator (see @ref Devices::add).
    //! @param p_robot Robot carrying the actuator.
    //! @return Nothing, or why the actuator does not fit the robot ("unknown
    //!   joint 'wrist'").
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<void> bind(Robot& /*p_robot*/)
    {
        return {};
    }

    // -------------------------------------------------------------------------
    //! Puts the actuator in a safe state: its resource failed. Called before
    //! each physics step while the resource stays failed, so it must be
    //! cheap. Does nothing by default.
    //! @param p_robot Robot carrying the actuator.
    // -------------------------------------------------------------------------
    virtual void disable(Robot& /*p_robot*/) noexcept
    {
        /* no-op */
    }

    // -------------------------------------------------------------------------
    //! @return The name of the actuator on its robot. Its resource is
    //!   @c <robot>.<name> (@ref DeviceSet::resource).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name() const
    {
        return m_name;
    }

    // -------------------------------------------------------------------------
    //! @return True when the caller may command the actuator now: code outside
    //!   the skills asks before it uses a device that a skill may hold, and
    //!   waits (the answers of a dialog wait for the end of the skill that
    //!   speaks).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isFree() const noexcept
    {
        return m_resources == nullptr ||
               m_resources->mayWrite(std::span(&m_resource, 1U));
    }

protected:

    // -------------------------------------------------------------------------
    //! @param p_name Actuator name, unique on its robot.
    // -------------------------------------------------------------------------
    explicit Actuator(std::string p_name) : m_name(std::move(p_name)) {}

    // -------------------------------------------------------------------------
    //! Checks that the caller may command this actuator: call it first in each
    //! method that is a command, before anything changes. An actuator that only
    //! commands joints does not need it: the @ref JointSet checks each one.
    //!
    //! Why each command and not one place: an actuator has its own commands
    //! (@c setSuction, @c say, @c drive), so the base class cannot see them.
    //! Test it: @c tests/Robot/TestActuatorRights.cpp does it for the actuators
    //! of RobotIK.
    //! @throws std::logic_error when the writer has no right to it (see
    //!   @ref ResourceManager::checkWrite).
    // -------------------------------------------------------------------------
    void checkWriter() const
    {
        if (m_resources != nullptr)
        {
            m_resources->checkWrite(std::span(&m_resource, 1U), m_name);
        }
    }

    // -------------------------------------------------------------------------
    //! Says that this actuator moves a joint: call it in @ref bind. A command to
    //! this joint then needs the resource of this actuator. When another
    //! actuator moves the same joint, the two resources overlap
    //! (@ref ResourceManager::overlap): two skills cannot hold them together.
    //! @param p_joints Joints of the robot.
    //! @param p_joint One of them.
    // -------------------------------------------------------------------------
    void guard(JointSet& p_joints, JointId p_joint) const;

private:

    //! Actuator and resource name.
    std::string m_name;
    //! Manager of @ref m_resource; null before the actuator is on a robot.
    ResourceManager* m_resources = nullptr;
    //! Resource of the actuator.
    ResourceId m_resource = NO_RESOURCE;
};

// ****************************************************************************
//! One motor that turns one joint (a wheel, the pan axis of a head).
//!
//! Why: a skill reserves the motor by its name, not the joint, so two
//! skills cannot drive the same wheel at once.
//!
//! @code
//! auto& left = runtime.addActuator<robotik::Motor>("left_motor",
//!                                                    "left_wheel_joint");
//! left.spin(AngularVelocity(4.0));
//! @endcode
// ****************************************************************************
class Motor final: public Actuator
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name Motor name, also its resource name.
    //! @param p_joint Name of the joint that turns.
    // -------------------------------------------------------------------------
    Motor(std::string p_name, std::string p_joint);

    // -------------------------------------------------------------------------
    //! Servos the joint to an angle (see @ref JointSet::moveTo).
    // -------------------------------------------------------------------------
    void moveTo(Radians p_position);

    // -------------------------------------------------------------------------
    //! Turns the joint at a constant speed until the next command.
    // -------------------------------------------------------------------------
    void spin(AngularVelocity p_velocity);

    // -------------------------------------------------------------------------
    //! Applies a torque with no loop (see @ref JointSet::push).
    // -------------------------------------------------------------------------
    void push(Torque p_effort);

    // -------------------------------------------------------------------------
    //! Commands a zero speed: the joint brakes and stays where it stops.
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Finds the joint by its name.
    //! @return Why not, if the joint is unknown or slides.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> bind(Robot& p_robot) override;

    // -------------------------------------------------------------------------
    //! Removes the torque: a failed motor lets its joint turn freely.
    // -------------------------------------------------------------------------
    void disable(Robot& p_robot) noexcept override;

    // -------------------------------------------------------------------------
    //! @return The angle of the joint, as measured.
    // -------------------------------------------------------------------------
    [[nodiscard]] Radians position() const;

    // -------------------------------------------------------------------------
    //! @return The speed of the joint, as measured.
    // -------------------------------------------------------------------------
    [[nodiscard]] AngularVelocity velocity() const;

    // -------------------------------------------------------------------------
    //! @return The torque that the last control step asked of the motor.
    // -------------------------------------------------------------------------
    [[nodiscard]] Torque effort() const;

    // -------------------------------------------------------------------------
    //! @return The joint that the motor turns, to read it in the
    //!   @ref JointSet.
    // -------------------------------------------------------------------------
    [[nodiscard]] Revolute joint() const
    {
        return m_joint;
    }

private:

    //! Name of the joint driven.
    std::string m_joint_name;
    //! Joint found by @ref bind.
    Revolute m_joint;
    //! Joints of the robot, set by @ref bind.
    JointSet* m_joints = nullptr;
};

// ****************************************************************************
//! Several joints commanded together (an arm, a head), under one name.
//!
//! Why: a skill that moves an arm reserves "arm", not six joints one by one.
//! The targets are given in the SI base unit of each joint (rad or m), in
//! the order of @ref joints, like a solution of the inverse kinematics.
//!
//! @code
//! auto& arm = runtime.addActuator<robotik::JointGroup>(
//!     "arm", std::vector<std::string>{ "joint1", "joint2", "joint3" });
//! arm.moveTo(std::vector<double>{ 0.0, 0.4, -0.2 });
//! if (arm.hasReached(0.01)) { ... }
//! @endcode
// ****************************************************************************
class JointGroup final: public Actuator
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name Group name, also its resource name.
    //! @param p_joints Joint names; empty takes every joint of the robot.
    // -------------------------------------------------------------------------
    JointGroup(std::string p_name, std::vector<std::string> p_joints = {});

    // -------------------------------------------------------------------------
    //! Servos every joint of the group toward its target.
    //! @param p_positions One target per joint, in the order of
    //!   @ref joints (rad or m).
    // -------------------------------------------------------------------------
    void moveTo(std::span<double const> p_positions)
    {
        if (p_positions.size() != m_joints.size())
        {
            raise<std::invalid_argument>("Joint group '" + name() +
                                         "': wrong number of targets");
        }
        for (std::size_t i = 0; i < m_joints.size(); ++i)
        {
            m_set->moveTo(m_joints[i], p_positions[i]);
        }
    }

    // -------------------------------------------------------------------------
    //! Tells whether the move of every joint is done.
    //! @param p_tolerance Largest error (rad or m).
    //! @param p_speed Largest speed (rad/s or m/s).
    //! @return True when every joint is within @p_tolerance of its target and
    //!   slower than @p_speed (see @ref JointSet::hasReached).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasReached(JointTolerance const& p_tolerance = {}) const;

    // -------------------------------------------------------------------------
    //! Servos every joint of the group where it is now.
    // -------------------------------------------------------------------------
    void hold();

    // -------------------------------------------------------------------------
    //! Finds the joints by their names, and guards them by the resource of
    //! the group.
    //! @return Why not, on an unknown joint name.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> bind(Robot& p_robot) override;

    // -------------------------------------------------------------------------
    //! Holds every joint where it is: a failed group brakes, and forgets where
    //! it was going. A joint that was free stays free (@ref JointSet::stop).
    // -------------------------------------------------------------------------
    void disable(Robot& p_robot) noexcept override;

    // -------------------------------------------------------------------------
    //! @return The joints of the group, in the order of the targets of
    //!   @ref moveTo.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<JointId const> joints() const
    {
        return m_joints;
    }

    // -------------------------------------------------------------------------
    //! @return True when @p_joint is in the group: a skill that reserves the
    //!   group may command it.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasJoint(JointId p_joint) const;

private:

    //! Joint names given at construction.
    std::vector<std::string> m_names;
    //! Joints found by @ref bind.
    std::vector<JointId> m_joints;
    //! Joints of the robot, set by @ref bind.
    JointSet* m_set = nullptr;
};

// ****************************************************************************
//! A suction cup mounted along +Z of a link.
//!
//! The command is the suction. That something is held is measured (a vacuum
//! sensor on hardware, a contact model in simulation, see @ref GraspModel).
//! What is held is not measured: a vacuum sensor cannot tell a red cube from
//! a blue one. The skill that took the object writes its name with
//! @ref setLabel, because the program knows what it went to take. The label
//! is the same in simulation and on hardware. When the vacuum is lost, the
//! label is cleared. A wrong label is found
//! by the assertions of the scenario, which read the truth.
//!
//! @code
//! auto* cup = robot.actuators().findFirst<robotik::VacuumGripper>();
//! cup->setSuction(true);          // the grasp model attaches what touches it
//! if (cup->isHolding())
//!     cup->setLabel("red_cube");  // what the program went to take
//! cup->setSuction(false);         // release; the label goes with the vacuum
//! @endcode
// ****************************************************************************
class VacuumGripper final: public Actuator
{
    // The runtime writes the measured vacuum (RobotRuntime::measureHolding).
    friend class RobotRuntime;

public:

    // -------------------------------------------------------------------------
    //! @param p_name Gripper name, also its resource name.
    //! @param p_link Flange link; empty uses the work frame of the robot.
    //! @param p_length Distance from the flange to the tip of the cup,
    //!   along +Z.
    // -------------------------------------------------------------------------
    VacuumGripper(std::string p_name,
                  std::string p_link = {},
                  Length p_length = Length(0.06));

    // -------------------------------------------------------------------------
    //! Checks that the flange link exists.
    //! @return Why not, on an unknown link.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> bind(Robot& p_robot) override;

    // -------------------------------------------------------------------------
    //! Stops the pump: a failed gripper drops what it holds.
    // -------------------------------------------------------------------------
    void disable(Robot& p_robot) noexcept override;

    // -------------------------------------------------------------------------
    //! @param p_robot Robot carrying the gripper.
    //! @return Where the flange is, in the robot base frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose flange(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    //! @param p_robot Robot carrying the gripper.
    //! @param p_extra Distance beyond the cup, along +Z of the flange (a
    //!   point inside the object held).
    //! @return Where the tip of the cup is, plus @p_extra, in the robot base
    //!   frame (m).
    // -------------------------------------------------------------------------
    [[nodiscard]] Vector3 tip(Robot const& p_robot,
                                 Length p_extra = Length(0.0)) const;

    // -------------------------------------------------------------------------
    //! @return True when the vacuum sensor says that an object is held.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isHolding() const
    {
        return m_holding;
    }

    // -------------------------------------------------------------------------
    //! Turns the pump on or off. Off releases the object at once.
    //! @param p_on True to suck.
    //! @throws std::logic_error when another skill holds the gripper (see
    //!   @ref ResourceManager::checkWrite).
    // -------------------------------------------------------------------------
    void setSuction(bool p_on)
    {
        checkWriter();
        m_suction = p_on;
    }

    // -------------------------------------------------------------------------
    //! @return True when the pump is commanded on (it may hold nothing).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isSuctionOn() const
    {
        return m_suction;
    }

    // -------------------------------------------------------------------------
    //! Names the object held, as the program knows it (see the class
    //! comment). Call it after @ref isHolding becomes true.
    //! @param p_object Name of the object, as in the beliefs.
    // -------------------------------------------------------------------------
    void setLabel(std::string p_object)
    {
        m_label = std::move(p_object);
    }

    // -------------------------------------------------------------------------
    //! @return The name given by @ref setLabel; empty when nothing is held or
    //!   the program did not say what it took.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& label() const
    {
        return m_label;
    }

    // -------------------------------------------------------------------------
    //! @return The flange link; empty for the work frame of the robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& link() const
    {
        return m_link;
    }

    // -------------------------------------------------------------------------
    //! @return The distance from the flange to the tip of the cup.
    // -------------------------------------------------------------------------
    [[nodiscard]] Length length() const
    {
        return m_length;
    }

private:

    // -------------------------------------------------------------------------
    //! Writes the measured vacuum. Losing the vacuum clears the label.
    //! @param p_holding True when an object is held.
    // -------------------------------------------------------------------------
    void measureHolding(bool p_holding)
    {
        if (m_holding && !p_holding)
        {
            m_label.clear();
        }
        m_holding = p_holding;
    }

private:

    //! Flange link; empty for the tool frame.
    std::string m_link;
    //! Flange to cup tip distance.
    Length m_length;
    //! Pump commanded on.
    bool m_suction = false;
    //! Vacuum measured.
    bool m_holding = false;
    //! What the program says it holds.
    std::string m_label;
};

// ****************************************************************************
//! A loudspeaker: the robot says a sentence.
//!
//! A skill calls @ref say to speak. In simulation, the mission records the
//! sentence like actor speech. A story condition such as `(said robot hello)`
//! can react, and a microphone can hear it. On hardware, a text-to-speech
//! program such as Piper reads @ref takeSaid. The speaker stays busy for the
//! estimated speech duration, based on @ref WORDS_PER_SECOND.
//!
//! @code
//! auto* voice = p_context.robot.actuators().findFirst<robotik::Speaker>();
//! if (!voice->isSpeaking(p_context.time))
//!     voice->say("hello", "Hello, can I help you?", "woman", p_context.time);
//! @endcode
// ****************************************************************************
class Speaker final: public Actuator
{
public:

    // ************************************************************************
    //! A sentence to say.
    // ************************************************************************
    struct Sentence
    {
        //! When it starts.
        Seconds time{ 0.0 };
        //! Id of the sentence, for @c (said robot id).
        std::string id;
        //! The words.
        std::string text;
        //! Whom it is said to, or empty.
        std::string to;
        //! What it tells, a value per slot: a microphone with the hearing
        //! @c meaning gives it with the words.
        std::map<std::string, std::string, std::less<>> tells;
        //! The slots it asks for (@c (asked robot name)).
        std::vector<std::string> asks;
    };

    //! Words said in one second: gives the time a sentence lasts.
    static constexpr double WORDS_PER_SECOND = 2.5;

    // -------------------------------------------------------------------------
    //! @param p_name Speaker name, also its resource name.
    // -------------------------------------------------------------------------
    explicit Speaker(std::string p_name) : Actuator(std::move(p_name)) {}

    // -------------------------------------------------------------------------
    //! Says a sentence: the speaker is busy for the time of its words (one
    //! second at least). A sentence said while busy is said too; it does
    //! not wait.
    //! @throws std::logic_error when another skill holds the speaker (see
    //!   @ref ResourceManager::checkWrite); nothing is said.
    //! @param p_id Id of the sentence.
    //! @param p_text The words.
    //! @param p_to Whom it is said to, or empty.
    //! @param p_now Clock of the robot.
    // -------------------------------------------------------------------------
    void
    say(std::string p_id, std::string p_text, std::string p_to, Seconds p_now);

    // -------------------------------------------------------------------------
    //! Says a sentence with its meaning: what it tells and asks. Same rules
    //! as the other @c say.
    //! @param p_sentence The sentence; its @c time is the clock of the robot.
    // -------------------------------------------------------------------------
    void say(Sentence p_sentence);

    // -------------------------------------------------------------------------
    //! Notes a sentence that was already said by something else than this
    //! program (another simulator, the robot itself). It is a fact, so no right
    //! to the speaker is asked; the speaker is busy for the time of its words.
    //! @param p_sentence The sentence; its @c time is the clock of the robot.
    // -------------------------------------------------------------------------
    void recordSaid(Sentence p_sentence);

    // -------------------------------------------------------------------------
    //! @param p_now Clock of the robot.
    //! @return True while the words of the last sentence last: wait before
    //!   the next one.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isSpeaking(Seconds p_now) const
    {
        return p_now < m_until;
    }

    // -------------------------------------------------------------------------
    //! Gives the sentences said since the last call, and forgets them (the
    //! mission or the text to speech engine reads them).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Sentence> takeSaid()
    {
        return std::exchange(m_pending, {});
    }

    //! @return True while @ref takeSaid has a sentence to give.
    [[nodiscard]] bool hasSaid() const
    {
        return !m_pending.empty();
    }

    // -------------------------------------------------------------------------
    //! Stops the words at once and forgets the sentences not read yet.
    // -------------------------------------------------------------------------
    void disable(Robot& /*p_robot*/) noexcept override
    {
        m_until = Seconds(0.0);
        m_pending.clear();
    }

private:

    //! Sentences not read yet.
    std::vector<Sentence> m_pending;
    //! End of the words of the last sentence.
    Seconds m_until{ 0.0 };
};

} // namespace robotik
