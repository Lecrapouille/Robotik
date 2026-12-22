// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotTeam.hpp"

#include "RobotIK/Hal/PhysicsWorld.hpp"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

#include <unistd.h>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The model of the devices fixed to the area: one link, no joint. Written
//! once per process in the folder of temporary files, since the runtime
//! reads a model from a file.
static std::filesystem::path const& devicesModel()
{
    static std::filesystem::path const path = []
    {
        std::filesystem::path const folder =
            std::filesystem::temp_directory_path();
        std::filesystem::path const file = folder / "robotik-cell-1.urdf";
        if (!std::filesystem::exists(file))
        {
            // Another process may write it too: same text, atomic rename.
            std::filesystem::path const draft =
                folder /
                ("robotik-cell-1." + std::to_string(::getpid()) + ".urdf");
            {
                std::ofstream out(draft);
                out << "<?xml version=\"1.0\"?>\n"
                       "<robot name=\"cell\">\n"
                       "  <link name=\"cell_base\"/>\n"
                       "</robot>\n";
            }
            std::filesystem::rename(draft, file);
        }
        return file;
    }();
    return path;
}

// -----------------------------------------------------------------------------
RobotTeam::RobotTeam()
    : m_resources(std::make_shared<ResourceManager>()),
      m_devices(std::make_unique<RobotRuntime>(devicesModel(),
                                               ToolMount{},
                                               m_resources))
{
    m_devices->setId(std::string(CELL_DEVICES));
}

// -----------------------------------------------------------------------------
RobotTeam::~RobotTeam() = default;

// -----------------------------------------------------------------------------
RobotRuntime& RobotTeam::createRobot(std::string const& p_id,
                                     std::filesystem::path const& p_urdf,
                                     ToolMount const& p_tool)
{
    auto runtime = std::make_unique<RobotRuntime>(p_urdf, p_tool, m_resources);
    runtime->setId(p_id);
    m_runtime_views.push_back(runtime.get());
    m_robot_views.push_back(&runtime->robot());
    m_robots.push_back(std::move(runtime));
    return *m_robots.back();
}

// -----------------------------------------------------------------------------
bool RobotTeam::isValidPeriod(Seconds p_dt)
{
    return p_dt.value() > 0.0 && std::isfinite(p_dt.value());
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
    m_devices->read(p_dt);
    syncClock();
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
