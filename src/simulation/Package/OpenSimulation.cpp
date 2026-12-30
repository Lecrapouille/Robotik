// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "PerceptionMock.hpp"
#include "StoryTalk.hpp"

#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <cmath>
#include <exception>

#include "Compages/World/World.hpp"

namespace robotik
{

// ----------------------------------------------------------------------------
Simulation::~Simulation()
{
    if (m_plugin != nullptr)
    {
        // The run is over and nobody can be told any more: a plugin that fails
        // here is closed all the same.
        (void)m_plugin->stop();
        m_plugin->detach();
    }
}

// ----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>> Simulation::open(Scenario p_scenario,
                                                     ScenarioLogic* p_logic)
{
    // The cell and the assertions report a wrong world by throwing: this
    // is the border where it becomes a message.
    try
    {
        auto world = std::make_unique<compages::world::World>();
        auto simulation = std::make_unique<Simulation>(
            *world, std::move(p_scenario), p_logic);
        simulation->m_owned_world = std::move(world);
        return simulation;
    }
    catch (std::exception const& error)
    {
        return failure(error.what());
    }
}

// ----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::open(std::filesystem::path const& p_file, ScenarioLogic* p_logic)
{
    ROBOTIK_TRY_LET(scenario, loadScenario(p_file, AssetResolver::standard()));
    return open(std::move(scenario), p_logic);
}

// ----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::openPlugin(std::filesystem::path const& p_file)
{
    return openPlugin(p_file, PluginSetup{});
}

// ----------------------------------------------------------------------------
Result<std::unique_ptr<Simulation>>
Simulation::openPlugin(std::filesystem::path const& p_file, PluginSetup p_setup)
{
    auto session = std::make_unique<PluginSession>();
    PluginSession& plugin = *session;
    plugin.setHeadless(true);
    plugin.scan(p_setup.plugins);
    ROBOTIK_TRY(within(p_file.string(), plugin.prepare(p_file)));
    Scenario scenario;
    if (p_setup.scenario)
    {
        ROBOTIK_TRY_ASSIGN(scenario, p_setup.scenario(plugin.assets()));
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(scenario, loadScenario(p_file, plugin.assets()));
    }
    ROBOTIK_TRY_LET(opened, open(std::move(scenario), plugin.logic()));
    // The simulation owns the library from here: whatever fails below, it is
    // closed after the code that it holds.
    opened->m_owned_plugin = std::move(session);
    opened->feed().setFraming(
        framingOf(plugin.catalog().matchScenario(p_file).package));
    ROBOTIK_TRY(within(p_file.string(), opened->plug(plugin)));
    return std::move(opened);
}

// ----------------------------------------------------------------------------
bool Simulation::run(Seconds p_limit, Seconds p_dt)
{
    if (!std::isfinite(p_dt.value()) || p_dt.value() <= 0.0)
    {
        return false;
    }
    // The limit is a time of the clock: what already ran counts.
    RunClock clock(Seconds{});
    clock.read(time());
    // Through step: a plugin gets its calls too.
    while (!finished() && clock.elapsed() < p_limit && !clock.isStopped())
    {
        step(p_dt);
        clock.read(time());
    }
    return finished() && passed();
}

} // namespace robotik
