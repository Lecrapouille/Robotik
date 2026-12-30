// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotTeam.hpp"

#include "RobotIK/Hal/PhysicsWorld.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The model of the devices fixed to the area: one link, no joint.
static constexpr char const* DEVICES_MODEL = R"(<?xml version="1.0"?>
<robot name="cell">
  <link name="cell_base"/>
</robot>
)";

// -----------------------------------------------------------------------------
RobotTeam::RobotTeam()
    : m_resources(std::make_shared<ResourceManager>()),
      m_devices(std::make_unique<RobotRuntime>(Urdf{ DEVICES_MODEL },
                                               ToolMount{},
                                               m_resources))
{
    m_devices->setId(std::string(CELL_DEVICES));
}

// -----------------------------------------------------------------------------
RobotTeam::~RobotTeam() = default;

// -----------------------------------------------------------------------------
RobotRuntime& RobotTeam::createRobot(std::string const& p_id,
                                     std::unique_ptr<RobotRuntime> p_runtime)
{
    p_runtime->setId(p_id);
    m_runtime_views.push_back(p_runtime.get());
    m_robot_views.push_back(&p_runtime->robot());
    m_robots.push_back(std::move(p_runtime));
    return *m_robots.back();
}

// -----------------------------------------------------------------------------
bool RobotTeam::isValidPeriod(Seconds p_dt)
{
    return p_dt.value() > 0.0 && std::isfinite(p_dt.value());
}

// -----------------------------------------------------------------------------
std::vector<std::string> RobotTeam::describeFaults() const
{
    std::vector<std::string> faults;
    auto const list = [&faults](RobotRuntime const& p_runtime)
    {
        std::string const id = p_runtime.robot().getId() + ": ";
        if (!p_runtime.getHealth().ok)
        {
            faults.push_back(id + p_runtime.getHealth().why);
        }
        JointSet const& joints = p_runtime.robot().getJoints();
        for (JointId joint = 0; joint < joints.countJoints(); ++joint)
        {
            if (joints.hasFault(joint))
            {
                faults.push_back(id + joints.getName(joint) + ": " +
                                 joints.getFault(joint));
            }
        }
    };
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        list(*robot);
    }
    list(*m_devices);
    return faults;
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotTeam::getHealthStatus() const
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        if (!robot->getHealth().ok)
        {
            return RobotRuntime::StepStatus::UNHEALTHY;
        }
    }
    return m_devices->getHealth().ok ? RobotRuntime::StepStatus::OK
                                     : RobotRuntime::StepStatus::UNHEALTHY;
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotTeam::step(Seconds p_dt)
{
    if (!isValidPeriod(p_dt))
    {
        return RobotRuntime::StepStatus::INVALID_PERIOD;
    }
    // The robots move together or not at all: one of them stopped stops
    // the step (they may share one physics).
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        if (robot->getStage() != RobotRuntime::Stage::ACTIVE)
        {
            return RobotRuntime::StepStatus::NOT_ACTIVE;
        }
    }
    if (m_devices->getStage() != RobotRuntime::Stage::ACTIVE)
    {
        return RobotRuntime::StepStatus::NOT_ACTIVE;
    }
    write(p_dt);
    advance(p_dt);
    read(p_dt);
    sense();
    return getHealthStatus();
}

// -----------------------------------------------------------------------------
void RobotTeam::write(Seconds p_dt)
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->secure();
        robot->write(p_dt);
    }
    m_devices->secure();
    m_devices->write(p_dt);
}

// -----------------------------------------------------------------------------
void RobotTeam::advance(Seconds p_dt)
{
    if (PhysicsWorld* const physics = getPhysics())
    {
        physics->advance(p_dt);
    }
}

// -----------------------------------------------------------------------------
void RobotTeam::read(Seconds p_dt)
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->read(p_dt);
    }
    placeMounted();
    m_devices->read(p_dt);
    syncClock();
}

// -----------------------------------------------------------------------------
void RobotTeam::placeMounted()
{
    for (Mount const& mount : m_mounts)
    {
        RobotRuntime const& parent = *mount.parent;
        BaseState truth;
        truth.pose = parent.getTrueWorldPose(mount.link) * mount.offset;
        BaseState estimate;
        estimate.pose = parent.robot().getWorldPose(mount.link) * mount.offset;
        // The child moves as a point of the carrier: v + w x r. The joints
        // of the carrier between its base and the link are not counted.
        auto carried = [](BaseState const& p_carrier, Pose const& p_at)
        {
            Twist twist = p_carrier.twist;
            double const w[3] = { twist.angular.x.value(),
                                  twist.angular.y.value(),
                                  twist.angular.z.value() };
            double const r[3] = { p_at.position.x - p_carrier.pose.position.x,
                                  p_at.position.y - p_carrier.pose.position.y,
                                  p_at.position.z - p_carrier.pose.position.z };
            twist.linear.x += LinearVelocity(w[1] * r[2] - w[2] * r[1]);
            twist.linear.y += LinearVelocity(w[2] * r[0] - w[0] * r[2]);
            twist.linear.z += LinearVelocity(w[0] * r[1] - w[1] * r[0]);
            return twist;
        };
        truth.twist = carried(parent.getTrueBase(), truth.pose);
        estimate.twist = carried(parent.robot().getBase(), estimate.pose);
        mount.child->placeOnCarrier(truth, estimate);
    }
}

// -----------------------------------------------------------------------------
void RobotTeam::sense()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->sense();
    }
    m_devices->sense();
}

// -----------------------------------------------------------------------------
void RobotTeam::reset()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->reset();
    }
    placeMounted();
    m_devices->reset();
    // One time for the new run: zero, then the time of the physics.
    m_clock->reset();
    syncClock();
}

// -----------------------------------------------------------------------------
void RobotTeam::syncClock()
{
    if (m_clock == &m_simulated_clock)
    {
        m_simulated_clock.set(getHost().getTime());
    }
}

// -----------------------------------------------------------------------------
PhysicsWorld* RobotTeam::getPhysics()
{
    return getHost().getPhysics();
}

// -----------------------------------------------------------------------------
PhysicsWorld const* RobotTeam::getPhysics() const
{
    return getHost().getPhysics();
}

// -----------------------------------------------------------------------------
RobotRuntime const* RobotTeam::findRuntime(std::string_view p_id) const
{
    for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
    {
        if (runtime->robot().getId() == p_id)
        {
            return runtime.get();
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
RobotRuntime* RobotTeam::findRuntime(std::string_view p_id)
{
    return const_cast<RobotRuntime*>(std::as_const(*this).findRuntime(p_id));
}

// -----------------------------------------------------------------------------
Robot const* RobotTeam::findRobot(std::string_view p_id) const
{
    RobotRuntime const* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}

// -----------------------------------------------------------------------------
Robot* RobotTeam::findRobot(std::string_view p_id)
{
    RobotRuntime* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}

} // namespace robotik
