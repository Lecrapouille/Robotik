// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Cell/RobotTeam.hpp"

#include "RobotIK/Cell/CellDesc.hpp"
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
RobotRuntime& RobotTeam::addRobot(std::string const& p_id,
                                  std::filesystem::path const& p_urdf,
                                  ToolMount const& p_tool)
{
    if (m_active)
    {
        throw std::logic_error("RobotTeam::addRobot: robot '" + p_id +
                               "' added once the team is active");
    }
    if (findRuntime(p_id) != nullptr)
    {
        throw std::invalid_argument("RobotTeam::addRobot: robot '" + p_id +
                                    "' is already in the team");
    }
    auto runtime = std::make_unique<RobotRuntime>(p_urdf, p_tool, m_resources);
    runtime->setId(p_id);
    m_runtime_views.push_back(runtime.get());
    m_robot_views.push_back(&runtime->robot());
    m_robots.push_back(std::move(runtime));
    return *m_robots.back();
}

// -----------------------------------------------------------------------------
void RobotTeam::activate()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->activate();
    }
    m_devices->activate();
    m_active = true;
}

// -----------------------------------------------------------------------------
void RobotTeam::requirePeriod(Seconds p_dt, char const* p_who)
{
    // A step moves the clock forward; zero would loop a run forever.
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument(std::string(p_who) +
                                    ": dt must be positive and finite");
    }
}

// -----------------------------------------------------------------------------
void RobotTeam::step(Seconds p_dt)
{
    requirePeriod(p_dt, "RobotTeam::step");
    write(p_dt);
    advance(p_dt);
    read(p_dt);
    sense();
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
RobotRuntime const& RobotTeam::requireRuntime(std::string_view p_id) const
{
    RobotRuntime const* const found = findRuntime(p_id);
    if (found == nullptr)
    {
        throw std::invalid_argument("The cell has no robot '" +
                                    std::string(p_id) + "'");
    }
    return *found;
}

// -----------------------------------------------------------------------------
RobotRuntime& RobotTeam::requireRuntime(std::string_view p_id)
{
    return const_cast<RobotRuntime&>(std::as_const(*this).requireRuntime(p_id));
}

// -----------------------------------------------------------------------------
RobotRuntime const& RobotTeam::onlyRuntime() const
{
    if (m_robots.size() != 1U)
    {
        std::string ids;
        for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
        {
            ids += (ids.empty() ? "" : ", ") + runtime->robot().getId();
        }
        throw std::logic_error("The cell has " +
                               std::to_string(m_robots.size()) + " robots (" +
                               ids + "): name one with requireRobot(id)");
    }
    return *m_robots.front();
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
