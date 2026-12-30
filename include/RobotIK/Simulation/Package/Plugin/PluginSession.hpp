// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PluginSession.hpp
//! Loads a plugin and prepares its scenario. It keeps both alive for as long as
//! the running simulation needs them.
//!
//! Tear-down order: stop the plugin, destroy the @ref robotik::Simulation (it
//! still uses the scenario logic), then @ref robotik::PluginSession::release which
//! shuts the plugin down and deletes the scenario logic. @ref
//! robotik::PluginSession::unload closes the library after that.
//!
//! Why a session: the code of the scenario logic lives in the library of the
//! plugin. If the library closes while the simulation still holds the logic,
//! the next call jumps into freed memory. The session holds the three
//! objects (the library, the plugin, the logic) and makes the host follow
//! one order to release them. Both hosts use it, so the order is written
//! once (doc/architecture/12-hosts-and-plugins.md).
//!
//! @par Contract
//! - Promises: assertion and skill events reach the plugin after the step, in
//!   order.
//! - Expects: the tear-down order above.
//! - Errors: each call that runs code of the plugin returns a
//!   @ref robotik::Result with the words of the plugin. Nothing is kept to be
//!   asked later, so nothing is forgotten: the caller has the error in hand.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Plugin/PluginCatalog.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginHost.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/Signal.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class PluginManager; // Simulation/Package/Plugin/PluginManager.hpp, private to the core

class ScenarioLogic;
class Simulation;

// ****************************************************************************
//! One loaded plugin and the scenario currently prepared on it.
//!
//! Both command-line and graphical hosts use this loading sequence: find the
//! scenario package, open its library, check its ids and API version, then
//! create its logic. @ref Simulation::openPlugin does it all for a program
//! without a window, and owns the session. The simulator, which shows the menus
//! and the panels of the plugin, keeps the session beside its shared drawing
//! world and gives it to the simulation with @ref Simulation::plug.
//! From there the simulation starts, updates and stops the plugin: no host
//! writes that loop again.
//!
//! Destroy the simulation before @ref release, because release deletes its
//! scenario logic.
//!
//! @code
//! robotik::PluginSession session;
//! session.scan();
//! ROBOTIK_TRY(session.prepare(file));
//! {
//!     robotik::Simulation simulation(world, scenario, session.logic());
//!     ROBOTIK_TRY(simulation.plug(session)); // starts the plugin
//!     while (!simulation.finished())
//!     {
//!         simulation.step(dt);               // updates it
//!     }
//! }                      // the plugin stops, the simulation is destroyed
//! session.release();
//! session.unload();
//! @endcode
// ****************************************************************************
class PluginSession: private compages::NotCopiable
{
public:

    //! An empty session: no package scanned, no plugin loaded.
    PluginSession();

    //! Releases the plugin and closes the library.
    ~PluginSession();

    // -------------------------------------------------------------------------
    //! Lists the packages, then the asset packs: the standard roots and the
    //! own pack of every package.
    //! @param p_extra Extra package or folder of packages; empty for none.
    // -------------------------------------------------------------------------
    void scan(std::filesystem::path const& p_extra = {});

    // -------------------------------------------------------------------------
    //! Refuses packages that declare @c graphics: true.
    //! @param p_headless True for a host without rendering.
    // -------------------------------------------------------------------------
    void setHeadless(bool p_headless)
    {
        m_headless = p_headless;
    }

    //! @return The packages found by @ref scan.
    [[nodiscard]] PluginCatalog const& catalog() const
    {
        return m_catalog;
    }

    //! @return Asset packs visible to the scenarios of the catalog.
    [[nodiscard]] AssetResolver const& assets() const
    {
        return m_assets;
    }

    //! @return Menus, panels and the scenario logic of the plugin.
    [[nodiscard]] PluginHost& host()
    {
        return m_host;
    }

    //! @copydoc host()
    [[nodiscard]] PluginHost const& host() const
    {
        return m_host;
    }

    //! @return Name of the prepared scenario, as in @c plugin.yaml.
    [[nodiscard]] std::string const& scenarioName() const
    {
        return m_scenario_name;
    }

    //! @return True when the plugin steps the simulation inside @c update
    //!   (@c clock: @c plugin); the host still chooses the pace
    //!   (@ref Pacer).
    [[nodiscard]] bool ownsClock() const
    {
        return m_owns_clock;
    }

    //! @return True from @ref prepare until @ref release.
    [[nodiscard]] bool active() const;

    // -------------------------------------------------------------------------
    //! Checks the asset packs and plugins the package depends on, loads the
    //! owning plugin and runs @c setup. The simulation does not exist yet:
    //! the returned scenario logic is what the host passes to it.
    //! @param p_scenario Scenario file.
    //! @return Why the scenario cannot run: it is in no package, a dependency is
    //!   missing, the library does not load, or the plugin refused.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(std::filesystem::path const& p_scenario);

    //! @return The scenario logic bound by the plugin in @c setup, or null.
    [[nodiscard]] ScenarioLogic* logic() const
    {
        return m_host.logic();
    }

    // -------------------------------------------------------------------------
    //! Pauses (true) or resumes (false) the plugin. Does nothing when it is
    //! already so.
    //! @return Why the plugin refused; it then keeps its state.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> setPaused(bool p_paused);

    //! Sends a key event (if the plugin subscribed to it).
    //! @return Why the plugin failed on it.
    [[nodiscard]] Result<void> publishKey(std::int32_t p_code);

    // -------------------------------------------------------------------------
    //! Sends an event, if the plugin subscribed to its kind and is set up.
    //! @return Why the plugin failed on it.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> publish(RobotIKEvent const& p_event);

    // -------------------------------------------------------------------------
    //! Drops menus, shuts the plugin down and destroys the instance. The
    //! simulation must already be destroyed.
    // -------------------------------------------------------------------------
    void release();

    // -------------------------------------------------------------------------
    //! Calls @ref release, then closes the library.
    // -------------------------------------------------------------------------
    void unload();

private:

    // The simulation that runs the plugin makes the calls below, in one order
    // (Simulation::plug, step, and its destructor).
    friend class Simulation;

    // -------------------------------------------------------------------------
    //! Gives the plugin the simulation built with its scenario logic.
    //! @param p_simulation Simulation; not owned.
    // -------------------------------------------------------------------------
    void attach(Simulation& p_simulation);

    //! Forgets the simulation, before it is destroyed.
    void detach();

    //! Starts the plugin.
    [[nodiscard]] Result<void> start();

    // -------------------------------------------------------------------------
    //! Calls the plugin @c update, then sends the assertion and skill events
    //! that changed.
    //! @param p_dt Duration of the step.
    //! @return The first failure; the events are sent whatever happened.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> update(Seconds p_dt);

    //! Calls the plugin @c stop. The simulation is still alive.
    [[nodiscard]] Result<void> stop();

    //! Loads the library of a package, and checks that it is the right one.
    [[nodiscard]] Result<void> load(PluginPackage const& p_package);
    //! Turns the status of a call to the plugin into a message: what the plugin
    //! said, else what the loader said, else @p p_what.
    [[nodiscard]] Result<void> check(RobotIKPluginStatus p_status,
                                     char const* p_what);
    //! Checks the asset packs and the plugins @p_package needs.
    [[nodiscard]] Result<void>
    checkDependencies(PluginPackage const& p_package) const;
    //! Sends an event of @p_kind with a name and a flag.
    [[nodiscard]] Result<void> publishKind(RobotIKEventKind p_kind,
                                           std::string_view p_name,
                                           std::int32_t p_flag);
    //! Sends the assertion and skill events announced since the last call.
    //! @return The first event on which the plugin failed; all are sent.
    [[nodiscard]] Result<void> emitRuntimeEvents();

    //! Packages found.
    PluginCatalog m_catalog;
    //! Asset packs of the standard roots and the packages.
    AssetResolver m_assets;
    //! Services given to the plugin.
    PluginHost m_host;
    //! Library and instance of the plugin (a private header: the hosts do
    //! not see the loader).
    std::unique_ptr<PluginManager> m_manager;
    //! Id of the loaded package.
    std::string m_package_id;
    //! Id of the prepared scenario.
    std::string m_scenario_id;
    //! Name of the prepared scenario.
    std::string m_scenario_name;
    //! The package needs a graphical host.
    bool m_graphics = false;
    //! The plugin advances the simulation.
    bool m_owns_clock = false;
    //! The host has no rendering.
    bool m_headless = false;
    //! Simulation attached, or null.
    Simulation* m_simulation = nullptr;
    //! Last state sent of each assertion: 0 failed, 1 passed, 2 unknown.
    std::vector<std::uint8_t> m_checks;
    //! Assertion colors announced by the simulation since the last step.
    std::vector<std::pair<std::size_t, bool>> m_pending_checks;
    //! Skills ended since the last step: name and final state.
    std::vector<std::pair<std::string, SkillState>> m_pending_skills;
    //! Listens to the assertions of the attached simulation.
    ScopedConnection<std::size_t, bool> m_check_link;
    //! Listens to the skills of the attached simulation.
    ScopedConnection<SkillId, SkillState> m_skill_link;
};

} // namespace robotik
