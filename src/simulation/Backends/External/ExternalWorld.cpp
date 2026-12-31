// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"

#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The backend of one robot: measures what the other simulator sent for it.
// ****************************************************************************
class ExternalMember final: public RobotBackend, public PhysicsWorld
{
public:

    // -------------------------------------------------------------------------
    ExternalMember(std::shared_ptr<ExternalWorld> p_world, std::string p_robot)
        : m_world(std::move(p_world)), m_robot(std::move(p_robot))
    {
    }

    // -------------------------------------------------------------------------
    void attach(RobotIo& p_robot) override
    {
        m_previous.assign(p_robot.countJoints(), 0.0);
    }

    // -------------------------------------------------------------------------
    void reset(RobotIo& p_robot) override
    {
        measure(p_robot, Seconds(0.0));
    }

    // -------------------------------------------------------------------------
    void write(RobotIo& /*p_robot*/, Seconds p_dt) noexcept override
    {
        m_period = p_dt;
    }

    // -------------------------------------------------------------------------
    void read(RobotIo& p_robot) noexcept override
    {
        measure(p_robot, m_period);
    }

    // -------------------------------------------------------------------------
    void advance(Seconds p_dt) noexcept override
    {
        m_world->advance(p_dt);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] PhysicsWorld const* shared() const noexcept override
    {
        return m_world.get();
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Seconds> time() const noexcept override
    {
        return m_world->time();
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return m_world->health(m_robot);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length>
    raycast(Vector3 const& p_origin,
            Vector3 const& p_direction,
            Length p_max) const noexcept override
    {
        return m_world->raycast(p_origin, p_direction, p_max);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Wrench>
    wrench(std::string const& p_link) const noexcept override
    {
        return m_world->wrench(p_link);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose>
    bodyPose(std::string const& p_body) const noexcept override
    {
        return m_world->bodyPose(p_body);
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Contact> contactList() const override
    {
        return m_world->contactList();
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] int contacts() const noexcept override
    {
        return m_world->contacts();
    }

    // -------------------------------------------------------------------------
    bool weld(std::string const& p_name, bool p_on) override
    {
        return m_world->weld(p_name, p_on);
    }

    // -------------------------------------------------------------------------
    bool placeBody(std::string const& p_body, Pose const& p_pose) override
    {
        return m_world->placeBody(p_body, p_pose);
    }

private:

    // -------------------------------------------------------------------------
    //! Writes the base and the joints received; the speed of a joint is its
    //! change since the last step.
    //! @param p_dt Time since the last step; zero at a reset (no speed).
    // -------------------------------------------------------------------------
    void measure(RobotIo& p_robot, Seconds p_dt)
    {
        if (std::optional<Pose> const base = m_world->findBase(m_robot))
        {
            p_robot.measureBase(BaseState{ *base, {} });
        }
        auto const& received = m_world->joints(m_robot);
        for (JointId id = 0; id < p_robot.countJoints(); ++id)
        {
            auto const found = received.find(p_robot.jointName(id));
            double const position = found == received.end()
                                        ? p_robot.position(id)
                                        : found->second;
            double const speed =
                p_dt.value() > 0.0 ? (position - m_previous[id]) / p_dt.value()
                                   : 0.0;
            m_previous[id] = position;
            if (p_robot.isPrismatic(id))
            {
                p_robot.measureJoint(
                    Prismatic{ id }, Length(position), LinearVelocity(speed));
            }
            else
            {
                p_robot.measureJoint(
                    Revolute{ id }, Radians(position), AngularVelocity(speed));
            }
        }
    }

    //! The world of the other simulator.
    std::shared_ptr<ExternalWorld> m_world;
    //! Id of the robot in the world file.
    std::string m_robot;
    //! Position of each joint at the last step, by joint id.
    std::vector<double> m_previous;
    //! Duration of the last period, for the speed of the joints.
    Seconds m_period{ 0.0 };
};

// -----------------------------------------------------------------------------
std::unique_ptr<RobotBackend>
ExternalWorld::member(std::shared_ptr<ExternalWorld> p_world,
                      std::string p_robot)
{
    return std::make_unique<ExternalMember>(std::move(p_world),
                                            std::move(p_robot));
}

// -----------------------------------------------------------------------------
void ExternalWorld::clear()
{
    m_time = Seconds(0.0);
    m_bases.clear();
    m_joints.clear();
    m_poses.clear();
    m_values.clear();
    m_health.clear();
}

// -----------------------------------------------------------------------------
RobotBackend::Health ExternalWorld::health(std::string_view p_robot) const
{
    auto const found = m_health.find(p_robot);
    return found == m_health.end() ? RobotBackend::Health{} : found->second;
}

// -----------------------------------------------------------------------------
double ExternalWorld::value(std::string_view p_name) const
{
    auto const found = m_values.find(p_name);
    return found == m_values.end() ? 0.0 : found->second;
}

// -----------------------------------------------------------------------------
std::optional<Pose> ExternalWorld::findPose(std::string_view p_id) const
{
    auto const found = m_poses.find(p_id);
    return found == m_poses.end() ? std::nullopt
                                  : std::optional<Pose>(found->second);
}

// -----------------------------------------------------------------------------
std::optional<Pose> ExternalWorld::findBase(std::string_view p_robot) const
{
    auto const found = m_bases.find(p_robot);
    return found == m_bases.end() ? std::nullopt
                                  : std::optional<Pose>(found->second);
}

// -----------------------------------------------------------------------------
std::map<std::string, double, std::less<>> const&
ExternalWorld::joints(std::string_view p_robot) const
{
    static std::map<std::string, double, std::less<>> const NONE;
    auto const found = m_joints.find(p_robot);
    return found == m_joints.end() ? NONE : found->second;
}

// -----------------------------------------------------------------------------
void ExternalWorld::advance(Seconds /*p_dt*/) noexcept {}

// -----------------------------------------------------------------------------
std::optional<Length> ExternalWorld::raycast(Vector3 const& /*p_origin*/,
                                             Vector3 const& /*p_direction*/,
                                             Length /*p_max*/) const noexcept
{
    return std::nullopt;
}

// -----------------------------------------------------------------------------
std::optional<Wrench>
ExternalWorld::wrench(std::string const& /*p_link*/) const noexcept
{
    return std::nullopt;
}

// -----------------------------------------------------------------------------
std::optional<Pose>
ExternalWorld::bodyPose(std::string const& p_body) const noexcept
{
    return findPose(p_body);
}

// -----------------------------------------------------------------------------
std::vector<Contact> ExternalWorld::contactList() const
{
    return {};
}

// -----------------------------------------------------------------------------
int ExternalWorld::contacts() const noexcept
{
    return 0;
}

// -----------------------------------------------------------------------------
bool ExternalWorld::weld(std::string const& /*p_name*/, bool /*p_on*/)
{
    return false;
}

// -----------------------------------------------------------------------------
bool ExternalWorld::placeBody(std::string const& /*p_body*/,
                              Pose const& /*p_pose*/)
{
    return false;
}

} // namespace robotik
