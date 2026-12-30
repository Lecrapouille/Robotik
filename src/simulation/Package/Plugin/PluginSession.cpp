// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Simulation/Package/Plugin/BuiltinPlugins.hpp"
#include "simulation/Package/Plugin/PluginManager.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cstring>
#include <span>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Copies a name into a fixed C buffer and terminates it.
static void
copyName(char* p_dest, std::size_t p_capacity, std::string_view p_value)
{
    if (p_dest == nullptr || p_capacity == 0U)
    {
        return;
    }
    std::size_t const count = std::min(p_value.size(), p_capacity - 1U);
    if (count > 0U)
    {
        std::memcpy(p_dest, p_value.data(), count);
    }
    p_dest[count] = '\0';
}

// ----------------------------------------------------------------------------
PluginSession::PluginSession() : m_manager(std::make_unique<PluginManager>()) {}

// ----------------------------------------------------------------------------
bool PluginSession::active() const
{
    return m_manager->state() == PluginState::Setup ||
           m_manager->state() == PluginState::Running ||
           m_manager->state() == PluginState::Paused ||
           m_manager->state() == PluginState::Stopped;
}

// -----------------------------------------------------------------------------
PluginSession::~PluginSession()
{
    detach();
    unload();
}

// -----------------------------------------------------------------------------
void PluginSession::scan(std::filesystem::path const& p_extra)
{
    m_catalog.scan(p_extra);
    m_assets = AssetResolver::standard();
    for (PluginPackage const& package : m_catalog.packages())
    {
        if (!package.resources.empty())
        {
            m_assets.addRoot(package.resources);
        }
    }
}

// -----------------------------------------------------------------------------
Result<void>
PluginSession::checkDependencies(PluginPackage const& p_package) const
{
    for (PackRequirement const& pack : p_package.packs)
    {
        std::string why;
        if (m_assets.findCompatible(pack.id, pack.version, why) == nullptr)
        {
            return failure(p_package.id + ": " + why);
        }
    }
    for (std::string const& plugin : p_package.plugins)
    {
        if (m_catalog.findPackage(plugin) == nullptr)
        {
            return failure(p_package.id + ": plugin '" + plugin +
                           "' is not installed");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::check(RobotIKPluginStatus p_status,
                                  char const* p_what)
{
    // Read and forgotten here: the error of one call never shows as the error
    // of the next one.
    std::string const said = m_host.takeError();
    if (p_status == ROBOTIK_PLUGIN_OK)
    {
        return success();
    }
    std::string const& why = said.empty() ? m_manager->error() : said;
    return failure(why.empty()
                       ? "plugin " + m_package_id + ": " + p_what + " failed"
                       : why);
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::load(PluginPackage const& p_package)
{
    // A plugin compiled into the program (web page) has no file.
    std::error_code error;
    if (findBuiltinPlugin(p_package.library.filename().string()) == nullptr &&
        !std::filesystem::is_regular_file(p_package.library, error))
    {
        return failure("plugin library not found: " +
                       p_package.library.string());
    }
    ROBOTIK_TRY(check(m_manager->load(p_package.library.string()), "load"));
    if (m_manager->id() != p_package.id)
    {
        unload();
        return failure("plugin id does not match plugin.yaml");
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::prepare(std::filesystem::path const& p_scenario)
{
    (void)m_host.takeError();
    m_owns_clock = false;
    if (m_catalog.packages().empty())
    {
        scan();
    }

    // --- The package of the scenario. ----------------------------------------
    PluginMatch matched = m_catalog.matchScenario(p_scenario);
    if (matched.package == nullptr)
    {
        // A scenario given by path: its own package, wherever it is.
        if (PluginPackage const* found = m_catalog.add(p_scenario))
        {
            if (!found->resources.empty())
            {
                m_assets.addRoot(found->resources);
            }
            matched = m_catalog.matchScenario(p_scenario);
        }
    }
    if (matched.package == nullptr || matched.scenario == nullptr)
    {
        unload();
        m_package_id.clear();
        return failure("scenario is not in a plugin package" +
                       std::string(matched.package != nullptr
                                       ? ": plugin.yaml does not list it"
                                       : ""));
    }
    PluginPackage const package = *matched.package;
    PluginScenario const chosen = *matched.scenario;

    // --- What the package needs. ---------------------------------------------
    if (m_headless && package.graphics)
    {
        unload();
        return failure("this plugin requires the simulator");
    }
    if (Result<void> met = checkDependencies(package); !met)
    {
        unload();
        return met;
    }

    // --- Its library: kept from one scenario of the package to the next. -----
    if (m_manager->loaded() &&
        (package.library.empty() || m_manager->id() != package.id))
    {
        unload();
    }
    m_package_id = package.id;
    if (m_manager->loaded())
    {
        release();
    }
    else if (!package.library.empty())
    {
        ROBOTIK_TRY(load(package));
    }
    m_host.setScenarioPath(chosen.file.string());
    m_scenario_id = chosen.id;
    m_scenario_name = chosen.name;
    m_graphics = package.graphics;
    if (package.library.empty())
    {
        return success(); // Scenarios only: no code, no scenario logic.
    }

    // --- Its scenario logic. -------------------------------------------------
    m_owns_clock = chosen.owns_clock;
    ROBOTIK_TRY(check(m_manager->create(m_host.api()), "create"));
    if (Result<void> ready =
            check(m_manager->setup(chosen.id), "scenario setup");
        !ready)
    {
        release();
        return ready;
    }
    return success();
}

// -----------------------------------------------------------------------------
void PluginSession::attach(Simulation& p_simulation)
{
    m_simulation = &p_simulation;
    m_host.attach(&p_simulation);
    m_pending_checks.clear();
    m_pending_skills.clear();
    // The events wait for the next update: the plugin sees them after its
    // own update, as before.
    m_check_link = ScopedConnection<std::size_t, bool>(
        p_simulation.assertionChanged,
        [this](std::size_t p_index, bool p_green)
        { m_pending_checks.emplace_back(p_index, p_green); });
    SkillScheduler& skills = p_simulation.mission().skills();
    m_skill_link = ScopedConnection<SkillId, SkillState>(
        skills.changed,
        [this, &skills](SkillId p_id, SkillState p_state)
        {
            if (p_state == SkillState::Succeeded ||
                p_state == SkillState::Failed)
            {
                m_pending_skills.emplace_back(skills.name(p_id), p_state);
            }
        });
}

// -----------------------------------------------------------------------------
void PluginSession::detach()
{
    m_check_link = {};
    m_skill_link = {};
    m_pending_checks.clear();
    m_pending_skills.clear();
    m_simulation = nullptr;
    m_host.detach();
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::start()
{
    m_checks.clear();
    // A package of scenarios only has no plugin to start.
    if (!m_manager->loaded())
    {
        return success();
    }
    ROBOTIK_TRY(check(m_manager->start(), "start"));
    return publishKind(ROBOTIK_EVENT_SCENARIO_STARTED, m_scenario_id, 0);
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::setPaused(bool p_paused)
{
    PluginState const from =
        p_paused ? PluginState::Running : PluginState::Paused;
    if (m_manager->state() != from)
    {
        return success();
    }
    return check(m_manager->pause(p_paused), p_paused ? "pause" : "resume");
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::update(Seconds p_dt)
{
    Result<void> updated = success();
    if (m_manager->state() == PluginState::Running)
    {
        updated = check(m_manager->update(p_dt.value()), "update");
    }
    // Sent even after a failure: they say what the step did.
    Result<void> sent = emitRuntimeEvents();
    return updated ? sent : updated;
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::publishKey(std::int32_t p_code)
{
    RobotIKEvent event{};
    event.size = static_cast<std::uint32_t>(sizeof(event));
    event.kind = static_cast<std::uint32_t>(ROBOTIK_EVENT_KEY_PRESSED);
    event.code = p_code;
    return publish(event);
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::publish(RobotIKEvent const& p_event)
{
    PluginState const state = m_manager->state();
    if (!m_host.subscribed(p_event.kind) ||
        (state != PluginState::Setup && state != PluginState::Running &&
         state != PluginState::Paused))
    {
        return success();
    }
    return check(m_manager->onEvent(p_event), "event");
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::publishKind(RobotIKEventKind p_kind,
                                        std::string_view p_name,
                                        std::int32_t p_flag)
{
    RobotIKEvent event{};
    event.size = static_cast<std::uint32_t>(sizeof(event));
    event.kind = static_cast<std::uint32_t>(p_kind);
    event.flag = p_flag;
    copyName(event.name, sizeof(event.name), p_name);
    return publish(event);
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::emitRuntimeEvents()
{
    if (m_simulation == nullptr)
    {
        return success();
    }
    Result<void> first = success();
    auto const send = [this, &first](RobotIKEventKind p_kind,
                                     std::string_view p_name,
                                     std::int32_t p_flag)
    {
        Result<void> const sent = publishKind(p_kind, p_name, p_flag);
        if (!sent && first)
        {
            first = sent;
        }
    };
    // Assertions first, then skills; one event per assertion and step, only
    // when its color differs from the last one sent.
    std::vector<Check> const& checks = m_simulation->checks();
    if (m_checks.size() != checks.size())
    {
        m_checks.assign(checks.size(), 2U);
        for (std::size_t i = 0; i < checks.size(); ++i)
        {
            m_pending_checks.emplace_back(i, ok(checks[i]));
        }
    }
    std::vector<std::uint8_t> latest(checks.size(), 2U);
    for (auto const& [index, green] : m_pending_checks)
    {
        if (index < latest.size())
        {
            latest[index] = green ? 1U : 0U;
        }
    }
    m_pending_checks.clear();
    for (std::size_t i = 0; i < checks.size(); ++i)
    {
        if (latest[i] != 2U && latest[i] != m_checks[i])
        {
            m_checks[i] = latest[i];
            send(ROBOTIK_EVENT_ASSERTION_CHANGED,
                 checks[i].text,
                 static_cast<std::int32_t>(latest[i]));
        }
    }
    for (auto const& [name, state] : m_pending_skills)
    {
        send(state == SkillState::Succeeded ? ROBOTIK_EVENT_SKILL_COMPLETED
                                            : ROBOTIK_EVENT_SKILL_FAILED,
             name,
             0);
    }
    m_pending_skills.clear();
    return first;
}

// -----------------------------------------------------------------------------
Result<void> PluginSession::stop()
{
    if (m_manager->state() != PluginState::Running &&
        m_manager->state() != PluginState::Paused)
    {
        return success();
    }
    Result<void> const told =
        publishKind(ROBOTIK_EVENT_SCENARIO_STOPPED, m_scenario_id, 0);
    Result<void> const stopped = check(m_manager->stop(), "stop");
    return stopped ? told : stopped;
}

// -----------------------------------------------------------------------------
void PluginSession::release()
{
    detach();
    m_host.clearUi();
    m_host.clearSubscriptions();
    if (m_manager->state() == PluginState::Running ||
        m_manager->state() == PluginState::Paused)
    {
        m_manager->stop();
    }
    m_manager->shutdown();
    m_host.clearLogic();
    m_manager->destroy();
    m_checks.clear();
}

// -----------------------------------------------------------------------------
void PluginSession::unload()
{
    release();
    m_manager->unload();
    m_package_id.clear();
    m_scenario_id.clear();
    m_scenario_name.clear();
}

} // namespace robotik
