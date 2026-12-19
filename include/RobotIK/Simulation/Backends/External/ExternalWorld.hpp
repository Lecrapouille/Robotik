// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ExternalWorld.hpp
//! The world of another simulator (Gazebo, a game engine): it owns the
//! physics and the time, and RobotIK plays the scenario on what it sends.
//!
//! The host writes what the other simulator sends: its time, the base and
//! the joints of each robot, the poses of the props and where the actors
//! start. The robots read it through @ref ExternalWorld::member, the cell
//! through @ref PhysicsWorld. Nothing is simulated here: no ray, no contact,
//! no weld.
//!
//! @par Contract
//! - Promises: a robot measures, at each step, the last base and joints
//!   received; a joint never received keeps its position; the clock is the
//!   last time received. A transport can report a lost link with setHealth.
//! - Expects: one writer, the host, between two steps of the cell.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/PhysicsWorld.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"

#include <map>
#include <set>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! What another simulator sends, read by the robots and the cell.
//! @code
//! world.setHealth("arm", false, "test transport disconnected");
//! // The next backend step fails the actuator resources of arm.
//! world.clear(); // A new connection starts healthy.
//! @endcode
// ****************************************************************************
class ExternalWorld final: public PhysicsWorld
{
public:

    // -------------------------------------------------------------------------
    //! The backend of one robot of the world: it measures the base and the
    //! joints received for that robot, and is the @ref PhysicsWorld of the
    //! world for its sensors.
    //! @param p_world World shared by every robot.
    //! @param p_robot Id of the robot in the world file.
    //! @return The backend to connect.
    // -------------------------------------------------------------------------
    [[nodiscard]] static std::unique_ptr<RobotBackend>
    member(std::shared_ptr<ExternalWorld> p_world, std::string p_robot);

    // -------------------------------------------------------------------------
    //! Forgets everything received: back to the world file.
    // -------------------------------------------------------------------------
    void clear();

    // -------------------------------------------------------------------------
    //! Reports whether a robot's transport still delivers commands and fresh
    //! measurements. The runtime fails its actuator resources on a lost link.
    //! Not in the control cycle: a transport event.
    //! @param p_robot Id of the robot.
    //! @param p_ok True when the link works.
    //! @param p_why The reason for a failure; the world keeps a copy of
    //!   each reason it receives, so that the pointer of
    //!   @c RobotBackend::Health::why stays valid.
    // -------------------------------------------------------------------------
    void setHealth(std::string const& p_robot, bool p_ok, std::string_view p_why = {})
    {
        char const* const why = m_reasons.emplace(p_why).first->c_str();
        m_health[p_robot] = RobotBackend::Health{ p_ok, why };
    }

    // -------------------------------------------------------------------------
    //! @return Last reported health, or healthy until a transport reports it.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotBackend::Health
    getHealth(std::string_view p_robot) const;

    // -------------------------------------------------------------------------
    //! Sets the time of the other simulator.
    //! @param p_time Its time now; it never goes back.
    // -------------------------------------------------------------------------
    void setTime(Seconds p_time)
    {
        m_time = p_time;
    }

    // -------------------------------------------------------------------------
    //! @return The last time received.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds getTime() const
    {
        return m_time;
    }

    // -------------------------------------------------------------------------
    //! Sets where the base of a robot is.
    //! @param p_robot Id of the robot.
    //! @param p_pose Its base frame in the world frame.
    // -------------------------------------------------------------------------
    void setBase(std::string const& p_robot, Pose const& p_pose)
    {
        m_bases[p_robot] = p_pose;
    }

    // -------------------------------------------------------------------------
    //! Sets the position of a joint of a robot.
    //! @param p_robot Id of the robot.
    //! @param p_joint Joint name in the URDF.
    //! @param p_position Angle (rad) or length (m).
    // -------------------------------------------------------------------------
    void setJoint(std::string const& p_robot,
                  std::string const& p_joint,
                  double p_position)
    {
        m_joints[p_robot][p_joint] = p_position;
    }

    // -------------------------------------------------------------------------
    //! Sets where an entity that is no robot is. A body follows it at each
    //! step; a prop and an actor start there at the next reset of the cell,
    //! instead of where the world file puts them.
    //! @param p_id Id of the entity.
    //! @param p_pose Its pose in the world frame.
    // -------------------------------------------------------------------------
    void setPose(std::string const& p_id, Pose const& p_pose)
    {
        m_poses[p_id] = p_pose;
    }

    // -------------------------------------------------------------------------
    //! Sets a value that the conditions read: a metric (@c visitor_registered)
    //! or the answer of a query, by its term (@c "(skill_succeeded CheckIn)").
    //! @param p_name Name of the metric, or the term of the query.
    //! @param p_value Its value now.
    // -------------------------------------------------------------------------
    void setValue(std::string const& p_name, double p_value)
    {
        m_values[p_name] = p_value;
    }

    // -------------------------------------------------------------------------
    //! @param p_name Name of a metric, or term of a query.
    //! @return Its last value received, 0 when none was.
    // -------------------------------------------------------------------------
    [[nodiscard]] double getValue(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! @param p_id Id of an entity that is no robot.
    //! @return Its last pose received, or nothing.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose> findPose(std::string_view p_id) const;

    // -------------------------------------------------------------------------
    //! @param p_robot Id of a robot.
    //! @return Its last base received, or nothing.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose> findBase(std::string_view p_robot) const;

    // -------------------------------------------------------------------------
    //! @param p_robot Id of a robot.
    //! @return The joint positions received for it, by joint name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, double, std::less<>> const&
    getJoints(std::string_view p_robot) const;

    // --- PhysicsWorld: what the other simulator does not send ----------------

    //! Does nothing: the other simulator moves its world itself.
    void advance(Seconds p_dt) noexcept override;

    //! @return Nothing: the other simulator casts the rays.
    [[nodiscard]] std::optional<Length> raycast(Vector3 const& p_origin,
                                                Vector3 const& p_direction,
                                                Length p_max) const noexcept override;

    // -------------------------------------------------------------------------
    //! @return Nothing: the other simulator measures the wrenches.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Wrench>
    wrench(std::string const& p_link) const noexcept override;

    // -------------------------------------------------------------------------
    //! @return The last pose received for @p p_body.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose>
    bodyPose(std::string const& p_body) const noexcept override;

    // -------------------------------------------------------------------------
    //! @return None: the other simulator has the contacts.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Contact> contactList() const override;

    // -------------------------------------------------------------------------
    //! @return Zero.
    // -------------------------------------------------------------------------
    [[nodiscard]] int contacts() const noexcept override;

    // -------------------------------------------------------------------------
    //! @return False: the other simulator holds the objects.
    // -------------------------------------------------------------------------
    bool weld(std::string const& p_name, bool p_on) override;

    // -------------------------------------------------------------------------
    //! @return False: the other simulator moves the objects.
    // -------------------------------------------------------------------------
    bool placeBody(std::string const& p_body, Pose const& p_pose) override;

private:

    //! Last time received.
    Seconds m_time{ 0.0 };
    //! Base of each robot, by robot id.
    std::map<std::string, Pose, std::less<>> m_bases;
    //! Joint positions of each robot, by robot id then joint name.
    std::map<std::string,
             std::map<std::string, double, std::less<>>,
             std::less<>>
        m_joints;
    //! Poses of the other entities, by id.
    std::map<std::string, Pose, std::less<>> m_poses;
    //! Metrics and query answers, by name or term.
    std::map<std::string, double, std::less<>> m_values;
    //! Connection state of each robot, reported by its transport.
    std::map<std::string, RobotBackend::Health, std::less<>> m_health;
    //! Every reason of a failure received, kept for the world's life: the
    //! runtimes hold pointers to them. Few distinct texts.
    std::set<std::string, std::less<>> m_reasons;
};

} // namespace robotik
