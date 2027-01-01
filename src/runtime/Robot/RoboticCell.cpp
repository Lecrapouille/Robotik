// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RoboticCell.hpp"

#include "RobotIK/Hal/PhysicsWorld.hpp"

#include <algorithm>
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
RoboticCell::RoboticCell()
    : m_resources(std::make_shared<ResourceManager>()),
      m_devices(std::make_unique<RobotRuntime>(Urdf{ DEVICES_MODEL },
                                               ToolMount{},
                                               m_resources))
{
    m_devices->setId(std::string(CELL_DEVICES));
}

// -----------------------------------------------------------------------------
RoboticCell::~RoboticCell() = default;

// -----------------------------------------------------------------------------
RobotRuntime& RoboticCell::createRobot(std::string const& p_id,
                                     std::unique_ptr<RobotRuntime> p_runtime)
{
    p_runtime->setId(p_id);
    m_runtime_views.push_back(p_runtime.get());
    m_robot_views.push_back(&p_runtime->robot());
    m_robots.push_back(std::move(p_runtime));
    return *m_robots.back();
}

// -----------------------------------------------------------------------------
Result<void> RoboticCell::activate()
{
    auto const start = [this]() -> Result<void>
    {
        ROBOTIK_TRY(checkPhysics());
        for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
        {
            ROBOTIK_TRY(robot->activate());
        }
        return m_devices->activate();
    };
    if (Result<void> started = start(); !started)
    {
        // A robot that refuses stops the others too: nobody watches half a
        // cell, and its drives must not stay on.
        deactivate();
        return started;
    }
    m_active = true;
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RoboticCell::checkPhysics() const
{
    PhysicsWorld const* const shared = physics();
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        if (robot->physics() != nullptr &&
            robot->physics()->shared() != shared->shared())
        {
            return failure("robot '" + robot->robot().id() +
                           "' has another physics than the robots before it: "
                           "a cell has one, which moves once per step");
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
void RoboticCell::deactivate()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->deactivate();
    }
    m_devices->deactivate();
    m_active = false;
}

// -----------------------------------------------------------------------------
Result<void> RoboticCell::acknowledge()
{
    Result<void> answer = m_devices->acknowledge();
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        Result<void> const one = robot->acknowledge();
        if (!one && answer)
        {
            answer = Result<void>(failure(one.error()));
        }
    }
    return answer;
}

// -----------------------------------------------------------------------------
bool RoboticCell::isValidPeriod(Seconds p_dt)
{
    return p_dt.value() > 0.0 && std::isfinite(p_dt.value());
}

// -----------------------------------------------------------------------------
std::vector<std::string> RoboticCell::describeFaults() const
{
    std::vector<std::string> faults;
    auto const list = [&faults](RobotRuntime const& p_runtime)
    {
        std::string const id = p_runtime.robot().id() + ": ";
        if (!p_runtime.health().ok)
        {
            faults.push_back(id + p_runtime.health().why);
        }
        JointSet const& joints = p_runtime.robot().joints();
        for (JointId joint = 0; joint < joints.countJoints(); ++joint)
        {
            if (joints.hasFault(joint))
            {
                faults.push_back(id + joints.name(joint) + ": " +
                                 joints.fault(joint));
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
RobotRuntime::StepStatus RoboticCell::healthStatus() const
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        if (!robot->health().ok)
        {
            return RobotRuntime::StepStatus::UNHEALTHY;
        }
    }
    return m_devices->health().ok ? RobotRuntime::StepStatus::OK
                                     : RobotRuntime::StepStatus::UNHEALTHY;
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RoboticCell::step(Seconds p_dt)
{
    if (!isValidPeriod(p_dt))
    {
        return RobotRuntime::StepStatus::INVALID_PERIOD;
    }
    // The robots move together or not at all: one of them stopped stops
    // the step (they may share one physics).
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        if (robot->stage() != RobotRuntime::Stage::ACTIVE)
        {
            return RobotRuntime::StepStatus::NOT_ACTIVE;
        }
    }
    if (m_devices->stage() != RobotRuntime::Stage::ACTIVE)
    {
        return RobotRuntime::StepStatus::NOT_ACTIVE;
    }
    write(p_dt);
    advance(p_dt);
    read(p_dt);
    // One time for all: the world follows the physics before the sensors read
    // it.
    syncWorld();
    sense();
    updateWorld();
    return healthStatus();
}

// -----------------------------------------------------------------------------
void RoboticCell::write(Seconds p_dt)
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
void RoboticCell::advance(Seconds p_dt)
{
    if (PhysicsWorld* const physics = this->physics())
    {
        physics->advance(p_dt);
    }
}

// -----------------------------------------------------------------------------
void RoboticCell::read(Seconds p_dt)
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
void RoboticCell::placeMounted()
{
    for (Mount const& mount : m_mounts)
    {
        RobotRuntime const& parent = *mount.parent;
        BaseState truth;
        truth.pose = parent.trueWorldPose(mount.link) * mount.offset;
        BaseState estimate;
        estimate.pose = parent.robot().worldPose(mount.link) * mount.offset;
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
        truth.twist = carried(parent.trueBase(), truth.pose);
        estimate.twist = carried(parent.robot().base(), estimate.pose);
        mount.child->placeOnCarrier(truth, estimate);
    }
}

// -----------------------------------------------------------------------------
void RoboticCell::sense()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->sense();
    }
    m_devices->sense();
}

// -----------------------------------------------------------------------------
void RoboticCell::restart()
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
void RoboticCell::syncClock()
{
    if (m_clock == &m_simulated_clock)
    {
        m_simulated_clock.set(host().time());
    }
}

// -----------------------------------------------------------------------------
RobotRuntime const& RoboticCell::host() const
{
    // The one that carries the shared physics, whatever the order of the
    // robots: the clock follows it.
    auto const simulated =
        std::ranges::find_if(m_robots,
                             [](std::unique_ptr<RobotRuntime> const& p_robot)
                             { return p_robot->physics() != nullptr; });
    if (simulated != m_robots.end())
    {
        return **simulated;
    }
    return m_robots.empty() || m_devices->physics() != nullptr
               ? *m_devices
               : *m_robots.front();
}

// -----------------------------------------------------------------------------
PhysicsWorld* RoboticCell::physics()
{
    return const_cast<PhysicsWorld*>(std::as_const(*this).physics());
}

// -----------------------------------------------------------------------------
PhysicsWorld const* RoboticCell::physics() const
{
    return host().physics();
}

// -----------------------------------------------------------------------------
RobotRuntime const* RoboticCell::findRuntime(std::string_view p_id) const
{
    for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
    {
        if (runtime->robot().id() == p_id)
        {
            return runtime.get();
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
RobotRuntime* RoboticCell::findRuntime(std::string_view p_id)
{
    return const_cast<RobotRuntime*>(std::as_const(*this).findRuntime(p_id));
}

// -----------------------------------------------------------------------------
Robot const* RoboticCell::findRobot(std::string_view p_id) const
{
    RobotRuntime const* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}

// -----------------------------------------------------------------------------
Robot* RoboticCell::findRobot(std::string_view p_id)
{
    RobotRuntime* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}

} // namespace robotik
