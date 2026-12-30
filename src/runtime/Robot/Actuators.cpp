// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Actuators.hpp"

#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
void Actuator::guard(JointSet& p_joints, JointId p_joint) const
{
    p_joints.guard(p_joint, *m_resources, m_resource);
}

// -----------------------------------------------------------------------------
Motor::Motor(std::string p_name, std::string p_joint)
    : Actuator(std::move(p_name)), m_joint_name(std::move(p_joint))
{
}

// -----------------------------------------------------------------------------
Result<void> Motor::bind(Robot& p_robot)
{
    m_joints = &p_robot.joints();
    JointId const id = m_joints->find(m_joint_name);
    if (id == NO_JOINT || m_joints->isPrismatic(id))
    {
        return failure("Motor '" + name() + "': no revolute joint '" +
                       m_joint_name + "'");
    }
    m_joint = Revolute{ id };
    guard(*m_joints, m_joint.id);
    return {};
}

// -----------------------------------------------------------------------------
void Motor::disable(Robot& /*p_robot*/) noexcept
{
    m_joints->release(m_joint.id);
}

// -----------------------------------------------------------------------------
void Motor::moveTo(Radians p_position)
{
    m_joints->moveTo(m_joint, p_position);
}

// -----------------------------------------------------------------------------
void Motor::spin(AngularVelocity p_velocity)
{
    m_joints->spin(m_joint, p_velocity);
}

// -----------------------------------------------------------------------------
void Motor::push(Torque p_effort)
{
    m_joints->push(m_joint, p_effort);
}

// -----------------------------------------------------------------------------
void Motor::stop()
{
    m_joints->spin(m_joint, AngularVelocity(0.0));
}

// -----------------------------------------------------------------------------
Radians Motor::position() const
{
    return m_joints->position(m_joint);
}

// -----------------------------------------------------------------------------
AngularVelocity Motor::velocity() const
{
    return m_joints->velocity(m_joint);
}

// -----------------------------------------------------------------------------
Torque Motor::effort() const
{
    return m_joints->effort(m_joint);
}

// -----------------------------------------------------------------------------
JointGroup::JointGroup(std::string p_name, std::vector<std::string> p_joints)
    : Actuator(std::move(p_name)), m_names(std::move(p_joints))
{
}

// -----------------------------------------------------------------------------
Result<void> JointGroup::bind(Robot& p_robot)
{
    m_set = &p_robot.joints();
    m_joints.clear();
    if (m_names.empty())
    {
        for (JointId id = 0; id < m_set->countJoints(); ++id)
        {
            m_joints.push_back(id);
        }
    }
    else
    {
        for (std::string const& joint : m_names)
        {
            JointId const id = m_set->find(joint);
            if (id == NO_JOINT)
            {
                return failure("Joint group '" + name() +
                               "': unknown joint '" + joint + "'");
            }
            m_joints.push_back(id);
        }
    }
    // A command for one of these joints requires a reservation for the whole
    // group.
    for (JointId const id : m_joints)
    {
        guard(*m_set, id);
    }
    return {};
}

// -----------------------------------------------------------------------------
void JointGroup::disable(Robot& /*p_robot*/) noexcept
{
    for (JointId const id : m_joints)
    {
        if (!isPositionMode(m_set->mode(id)))
        {
            m_set->hold(id);
        }
    }
}

// -----------------------------------------------------------------------------
bool JointGroup::hasJoint(JointId p_joint) const
{
    return std::ranges::find(m_joints, p_joint) != m_joints.end();
}

// -----------------------------------------------------------------------------
void JointGroup::hold()
{
    for (JointId const id : m_joints)
    {
        m_set->hold(id);
    }
}

// -----------------------------------------------------------------------------
bool JointGroup::hasReached(JointTolerance const& p_tolerance) const
{
    return std::ranges::all_of(
        m_joints,
        [this, p_tolerance](JointId p_id)
        { return m_set->hasReached(p_id, p_tolerance); });
}

// -----------------------------------------------------------------------------
VacuumGripper::VacuumGripper(std::string p_name,
                             std::string p_link,
                             Length p_length)
    : Actuator(std::move(p_name)), m_link(std::move(p_link)), m_length(p_length)
{
}

// -----------------------------------------------------------------------------
Result<void> VacuumGripper::bind(Robot& p_robot)
{
    if (m_link.empty())
    {
        m_link = p_robot.tool();
    }
    if (!p_robot.kinematics().hasFrame(m_link))
    {
        return failure("Vacuum gripper '" + name() + "': unknown link '" +
                       m_link + "'");
    }
    return {};
}

// -----------------------------------------------------------------------------
void VacuumGripper::disable(Robot& /*p_robot*/) noexcept
{
    m_suction = false;
}

// -----------------------------------------------------------------------------
Pose VacuumGripper::flange(Robot const& p_robot) const
{
    return p_robot.requireFramePose(m_link);
}

// -----------------------------------------------------------------------------
Vector3 VacuumGripper::tip(Robot const& p_robot, Length p_extra) const
{
    return flange(p_robot) * Vector3(0.0, 0.0, (m_length + p_extra).value());
}

// -----------------------------------------------------------------------------
void Speaker::say(std::string p_id,
                  std::string p_text,
                  std::string p_to,
                  Seconds p_now)
{
    say(Sentence{
        p_now, std::move(p_id), std::move(p_text), std::move(p_to), {}, {} });
}

// -----------------------------------------------------------------------------
void Speaker::say(Sentence p_sentence)
{
    checkWriter();
    recordSaid(std::move(p_sentence));
}

// -----------------------------------------------------------------------------
void Speaker::recordSaid(Sentence p_sentence)
{
    std::size_t words = 0;
    bool in_word = false;
    for (char const c : p_sentence.text)
    {
        bool const space = c == ' ' || c == '\t' || c == '\n';
        words += (!space && !in_word) ? 1U : 0U;
        in_word = !space;
    }
    double const length =
        std::max(1.0, static_cast<double>(words) / WORDS_PER_SECOND);
    m_until = p_sentence.time + Seconds(length);
    m_pending.push_back(std::move(p_sentence));
}

} // namespace robotik
