// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PluginAPI.hpp
//! Helps a C++ plugin provide its functions through the C interface used by
//! RobotIK.
//!
//! A plugin says which scenario logic runs each scenario (@ref robotik::ScenarioPlugin),
//! gives a static @c describe(), and exports itself with
//! @ref ROBOTIK_EXPORT_PLUGIN. The helpers turn the C calls of
//! @c PluginABI.h into virtual calls, and C++ exceptions into error
//! statuses: nothing C++ crosses the border.
//!
//! A plugin with one logic for all its scenarios is two lines:
//!
//! @code
//! using MyPlugin = robotik::LogicPlugin<MyLogic, "robotik.my_plugin">;
//! ROBOTIK_EXPORT_PLUGIN(MyPlugin)
//! @endcode
//!
//! @par Contract
//! - Promises: a C++ exception in a plugin becomes an error status at the
//!   border; nothing C++ crosses it.
//! - Expects: @c describe().id equals @c plugin.id of @c plugin.yaml; the
//!   scenario ids of the logic table are listed in it.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Plugin/PluginABI.h"
#include "RobotIK/Simulation/Package/Plugin/PluginCanvas.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <algorithm>
#include <concepts>
#include <cstdint>
#include <exception>
#include <functional>
#include <initializer_list>
#include <list>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace robotik
{

class Simulation;

// ****************************************************************************
//! Identity published by @c robotik_plugin_query, before any instance.
//!
//! @c plugin.yaml is the description of the package: the host only checks
//! that @ref id matches it. The other fields are optional.
//!
//! @code
//! static robotik::PluginInfo describe()
//! {
//!     return { .id = "robotik.hello_world", .name = "Hello world" };
//! }
//! @endcode
// ****************************************************************************
struct PluginInfo
{
    //! Plugin id; must equal @c plugin.id of @c plugin.yaml.
    std::string id{};
    //! Name shown to the user.
    std::string name{};
    //! Version text.
    std::string version{};
    //! Group in the plugin list.
    std::string category{};
};

// ****************************************************************************
//! The C++ functions behind the menus and panels of one plugin instance.
//!
//! The C border only takes a function pointer and a @c void*. This
//! keeps the lambdas alive until the instance is destroyed, so a plugin
//! writes @c [this] { home(); } instead of a static trampoline.
// ****************************************************************************
struct HostCallbacks
{
    //! A function and where to report its exception.
    template <class F>
    struct Slot
    {
        F function;                          //!< What the user wrote.
        RobotIKHostAPI const* api = nullptr; //!< To report an exception.
    };

    //! Menu actions (a list: the addresses given to the host stay valid).
    std::list<Slot<std::function<void()>>> actions;
    //! Panel drawings.
    std::list<Slot<std::function<void(Canvas const&)>>> panels;
};

// ****************************************************************************
//! Services of the host, seen from the plugin.
//!
//! The plugin and the host talk through a C table of functions
//! (PluginABI.h), so that they can be built apart. This class wraps the
//! table in C++: strings instead of @c char*, lambdas instead of a function
//! pointer and a @c void*. It is a cheap copyable view; every method does
//! nothing when the host lacks the service, so a plugin runs in the
//! simulator and in Headless alike. Keep a copy to reach the simulation
//! later (from a menu action, for example): @ref simulation is null before
//! the run exists and after it ends.
//!
//! @code
//! p_host.log(ROBOTIK_LOG_INFO, "ready");
//! p_host.subscribe(ROBOTIK_EVENT_KEY_PRESSED);
//! p_host.addMenuItem("My plugin", "Home", [this] { home(); });
//! p_host.addPanel("my_plugin", "My plugin",
//!                 [this](robotik::Canvas const& p_canvas)
//!                 { p_canvas.text("laps " + std::to_string(m_laps)); });
//! @endcode
// ****************************************************************************
class Host
{
public:

    //! Host without services.
    Host() = default;

    //! @param p_api C services of the host; must outlive this view.
    //! @param p_callbacks Where the menu and panel functions live, or null.
    Host(RobotIKHostAPI const* p_api, HostCallbacks* p_callbacks = nullptr)
        : m_api(p_api), m_callbacks(p_callbacks)
    {
    }

    //! @return True when connected to a host.
    [[nodiscard]] bool valid() const
    {
        return m_api != nullptr && m_api->host != nullptr;
    }

    // -------------------------------------------------------------------------
    //! Writes a message in the host log.
    //! @param p_level @c ROBOTIK_LOG_INFO, @c ROBOTIK_LOG_WARNING or
    //!   @c ROBOTIK_LOG_ERROR.
    //! @param p_message Text to write.
    // -------------------------------------------------------------------------
    void log(int p_level, std::string_view p_message) const
    {
        if (valid() && m_api->log != nullptr)
        {
            std::string text(p_message);
            m_api->log(m_api->host, p_level, text.c_str());
        }
    }

    // -------------------------------------------------------------------------
    //! Reports an error to the host, shown to the user. A plugin step can
    //! also throw: the message reaches the user the same way.
    //! @param p_message What went wrong.
    // -------------------------------------------------------------------------
    void error(std::string_view p_message) const
    {
        if (valid() && m_api->report_error != nullptr)
        {
            std::string text(p_message);
            m_api->report_error(m_api->host, text.c_str());
        }
    }

    // -------------------------------------------------------------------------
    //! Asks for one kind of event; only those reach @ref Plugin::onEvent.
    //! @param p_kind Kind of event.
    // -------------------------------------------------------------------------
    void subscribe(RobotIKEventKind p_kind) const
    {
        if (valid() && m_api->subscribe != nullptr)
        {
            m_api->subscribe(m_api->host, static_cast<std::uint32_t>(p_kind));
        }
    }

    // -------------------------------------------------------------------------
    //! Adds a menu entry.
    //! @param p_menu Menu holding the entry.
    //! @param p_item Text of the entry.
    //! @param p_action Called when the user picks it; an exception is
    //!   reported to the user.
    //! @return Handle for @ref removeUi, or 0 on failure.
    // -------------------------------------------------------------------------
    std::uint32_t addMenuItem(std::string_view p_menu,
                              std::string_view p_item,
                              std::function<void()> p_action) const
    {
        if (!valid() || m_api->add_menu_item == nullptr || m_callbacks == nullptr)
        {
            return 0;
        }
        m_callbacks->actions.push_back({ std::move(p_action), m_api });
        std::string menu(p_menu);
        std::string item(p_item);
        return m_api->add_menu_item(m_api->host,
                                    menu.c_str(),
                                    item.c_str(),
                                    &runAction,
                                    &m_callbacks->actions.back());
    }

    // -------------------------------------------------------------------------
    //! Adds a panel, drawn every frame.
    //! @param p_id Stable key, to remember the layout.
    //! @param p_title Window title.
    //! @param p_draw Draws the panel on the canvas (see @ref Canvas).
    //! @return Handle for @ref removeUi, or 0 on failure.
    // -------------------------------------------------------------------------
    std::uint32_t addPanel(std::string_view p_id,
                           std::string_view p_title,
                           std::function<void(Canvas const&)> p_draw) const
    {
        if (!valid() || m_api->add_panel == nullptr || m_callbacks == nullptr)
        {
            return 0;
        }
        m_callbacks->panels.push_back({ std::move(p_draw), m_api });
        std::string id(p_id);
        std::string title(p_title);
        return m_api->add_panel(m_api->host,
                                id.c_str(),
                                title.c_str(),
                                &runPanel,
                                &m_callbacks->panels.back());
    }

    // -------------------------------------------------------------------------
    //! Removes a menu entry or a panel.
    //! @param p_handle Handle returned by @ref addMenuItem or @ref addPanel.
    // -------------------------------------------------------------------------
    void removeUi(std::uint32_t p_handle) const
    {
        if (valid() && m_api->remove_ui != nullptr)
        {
            m_api->remove_ui(m_api->host, p_handle);
        }
    }

    // -------------------------------------------------------------------------
    //! @return The scenario file being run, or empty.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string scenarioPath() const
    {
        if (!valid() || m_api->scenario_path == nullptr)
        {
            return {};
        }
        char const* path = m_api->scenario_path(m_api->host);
        return path != nullptr ? std::string(path) : std::string{};
    }

    // -------------------------------------------------------------------------
    //! @return The simulation of the run, or null (before it is built, or
    //!   after it is destroyed).
    // -------------------------------------------------------------------------
    [[nodiscard]] Simulation* simulation() const;

    // -------------------------------------------------------------------------
    //! Gives the host the scenario logic of the plugin; the host passes it to the
    //! simulation it builds. Call it in @ref Plugin::setup (a
    //! @ref ScenarioPlugin does it for you).
    //! @param p_logic ScenarioLogic owned by the plugin; must outlive the run.
    // -------------------------------------------------------------------------
    void bindLogic(ScenarioLogic& p_logic) const;

private:

    //! Reports a message, if the host can receive it.
    static void report(RobotIKHostAPI const* p_api, char const* p_message)
    {
        if (p_api != nullptr && p_api->report_error != nullptr &&
            p_api->host != nullptr)
        {
            p_api->report_error(p_api->host, p_message);
        }
    }

    //! C trampoline of a menu action; no exception crosses the border.
    static void runAction(void* p_slot)
    {
        auto const* call =
            static_cast<HostCallbacks::Slot<std::function<void()>> const*>(p_slot);
        try
        {
            call->function();
        }
        catch (std::exception const& error)
        {
            report(call->api, error.what());
        }
        catch (...)
        {
            report(call->api, "plugin menu action failed");
        }
    }

    //! C trampoline of a panel; no exception crosses the border.
    static void runPanel(void* p_slot, RobotIKCanvas const* p_canvas)
    {
        auto const* call = static_cast<
            HostCallbacks::Slot<std::function<void(Canvas const&)>> const*>(p_slot);
        try
        {
            call->function(Canvas(p_canvas));
        }
        catch (std::exception const& error)
        {
            report(call->api, error.what());
        }
        catch (...)
        {
            report(call->api, "plugin panel failed");
        }
    }

    //! C services of the host, or null.
    RobotIKHostAPI const* m_api = nullptr;
    //! Functions of the menus and panels, or null.
    HostCallbacks* m_callbacks = nullptr;
};

// ****************************************************************************
//! Base of a plugin instance. Override the steps the demo needs.
//!
//! A plugin is a shared library that the hosts load when the user picks one
//! of its scenarios. This class is its C++ side: the macro
//! @c ROBOTIK_EXPORT_PLUGIN turns it into the C functions that the host
//! looks for, so nothing C++ crosses the border of the library.
//!
//! The host calls static @c describe before creating the plugin. If a plugin
//! method cannot continue, it throws an exception. The host reports the message
//! and receives an error status. Setup errors return @c
//! ROBOTIK_PLUGIN_ERR_SETUP; other method errors return @c
//! ROBOTIK_PLUGIN_ERR_RUNTIME.
//!
//! The host calls: @ref setup, @ref start, then @ref update after each
//! simulation step (and @ref onEvent, @ref pause when they happen), then
//! @ref stop and @ref shutdown.
//!
//! Most plugins only give a scenario logic: use @ref LogicPlugin (one logic) or
//! derive from @ref ScenarioPlugin (one per scenario) instead. A plugin keeps no world entity between calls
//! (find them by id), and does not decide if a run passes: the assertions of
//! the scenario do. Errors are exceptions rather than status codes, so the
//! code of a plugin has no error plumbing; the C border turns them into
//! codes.
//!
//! @code
//! void MyPlugin::onEvent(robotik::Host&, RobotIKEvent const& p_event)
//! {
//!     if (p_event.kind == ROBOTIK_EVENT_KEY_PRESSED && p_event.code == 'H')
//!         home();
//! }
//! @endcode
// ****************************************************************************
class Plugin
{
public:

    virtual ~Plugin() = default;

    // -------------------------------------------------------------------------
    //! Prepares a scenario, before the simulation exists: create the scenario logic
    //! and bind it (@ref Host::bindLogic), add menus and panels.
    //! @param p_host Services of the host.
    //! @param p_scenario Scenario id, as listed in @c plugin.yaml.
    //! @throws std::exception for an unknown scenario.
    // -------------------------------------------------------------------------
    virtual void setup(Host& /*p_host*/, std::string_view /*p_scenario*/) {}

    //! The run starts.
    virtual void start(Host& /*p_host*/) {}

    //! Called after each simulation step of duration @p_dt.
    virtual void update(Host& /*p_host*/, Seconds /*p_dt*/) {}

    //! Receives an event subscribed with @ref Host::subscribe.
    virtual void onEvent(Host& /*p_host*/, RobotIKEvent const& /*p_event*/) {}

    //! The run is paused (@p_paused true) or resumed.
    virtual void pause(Host& /*p_host*/, bool /*p_paused*/) {}

    //! The run ended.
    virtual void stop(Host& /*p_host*/) {}

    //! The host destroyed the simulation: free the scenario logic and the rest.
    virtual void shutdown(Host& /*p_host*/) {}
};

//! Builds the scenario logic of one scenario.
using LogicFactory = std::function<std::unique_ptr<ScenarioLogic>()>;

// ----------------------------------------------------------------------------
//! @return A @ref LogicFactory building @c T from @p p_args (copied).
//!
//! @code
//! { "painter_pddl", robotik::logic<PainterScenario>(true) }
//! @endcode
// ----------------------------------------------------------------------------
template <class T, class... Args>
[[nodiscard]] LogicFactory logic(Args... p_args)
{
    return [=]() -> std::unique_ptr<ScenarioLogic>
    { return std::make_unique<T>(p_args...); };
}

// ****************************************************************************
//! A plugin that gives one scenario logic per scenario.
//!
//! A demo plugin mostly says "this scenario runs this scenario logic". The
//! table says it once, or gives the logic of every scenario, then the
//! exceptions; the base creates the scenario logic, binds it, refuses an
//! unknown scenario (the message lists the known ids) and frees the scenario logic
//! at the end.
//!
//! @code
//! class PainterPlugin final: public robotik::ScenarioPlugin
//! {
//! public:
//!     static robotik::PluginInfo describe() { return { .id = "robotik.painter" }; }
//!     PainterPlugin()
//!         : ScenarioPlugin({ { "painter", robotik::logic<PainterScenario>(false) },
//!                           { "painter_pddl", robotik::logic<PainterScenario>(true) } })
//!     {
//!     }
//! };
//! ROBOTIK_EXPORT_PLUGIN(PainterPlugin)
//! @endcode
//!
//! To add a menu or a panel, override @ref setup, call
//! @c ScenarioPlugin::setup first, then use the host.
//!
//! The scenario logic lives from @ref setup to @ref shutdown: the host destroys the
//! simulation before @ref shutdown, so the scenario logic never outlives the cell
//! that points to it. @ref logic returns null when the current scenario
//! runs a scenario logic of another type. A plugin that chooses its scenario logic in
//! another way (from a parameter of the scenario, say) derives from
//! @ref Plugin instead. The table is a constructor argument, not a virtual
//! method, so that the ids of @c plugin.yaml appear once in the C++ code,
//! next to the class that runs them.
// ****************************************************************************
class ScenarioPlugin: public Plugin
{
public:

    //! @param p_logics Scenario id (as in @c plugin.yaml) and its scenario logic.
    ScenarioPlugin(
        std::initializer_list<std::pair<std::string_view, LogicFactory>>
            p_logics)
        : ScenarioPlugin({}, p_logics)
    {
    }

    //! @param p_common The scenario logic of every scenario of @c plugin.yaml.
    //! @param p_others The scenarios that run another one.
    explicit ScenarioPlugin(
        LogicFactory p_common,
        std::initializer_list<std::pair<std::string_view, LogicFactory>>
            p_others = {})
        : m_factories(p_others.begin(), p_others.end()),
          m_common(std::move(p_common))
    {
    }

    // -------------------------------------------------------------------------
    //! Creates and binds the scenario logic of @p p_scenario.
    //! @throws std::invalid_argument for a scenario not in the table.
    // -------------------------------------------------------------------------
    void setup(Host& p_host, std::string_view p_scenario) override
    {
        m_logic.reset();
        m_scenario = std::string(p_scenario);
        auto const found =
            std::ranges::find(m_factories,
                              p_scenario,
                              &std::pair<std::string, LogicFactory>::first);
        LogicFactory const& factory =
            found == m_factories.end() ? m_common : found->second;
        if (!factory)
        {
            std::string known;
            for (auto const& [id, unused] : m_factories)
            {
                known += (known.empty() ? "" : ", ") + id;
            }
            throw std::invalid_argument("unknown scenario '" + m_scenario +
                                        "' (this plugin runs: " + known + ")");
        }
        m_logic = factory();
        p_host.bindLogic(*m_logic);
    }

    //! Frees the scenario logic.
    void shutdown(Host& /*p_host*/) override
    {
        m_logic.reset();
    }

protected:

    //! @return Id of the scenario being set up or run.
    [[nodiscard]] std::string const& scenario() const
    {
        return m_scenario;
    }

    //! @return The scenario logic of the scenario, as a @c T, or null.
    template <class T = ScenarioLogic>
    [[nodiscard]] T* logic() const
    {
        return dynamic_cast<T*>(m_logic.get());
    }

private:

    //! Scenario ids and their scenario logics.
    std::vector<std::pair<std::string, LogicFactory>> m_factories;
    //! Scenario logic of the scenarios not in the table, or empty.
    LogicFactory m_common;
    //! Id of the current scenario.
    std::string m_scenario;
    //! ScenarioLogic of the current scenario, or null.
    std::unique_ptr<ScenarioLogic> m_logic;
};

// ****************************************************************************
//! A plugin id written as a template argument.
// ****************************************************************************
struct PluginId
{
    template <std::size_t N>
    consteval PluginId(char const (&p_text)[N])
    {
        static_assert(N <= sizeof(text), "plugin id too long");
        std::copy_n(p_text, N, text);
    }

    char text[64]{}; //!< The id, ended by a zero.
};

// ****************************************************************************
//! A plugin whose scenarios all run the same scenario logic: they differ by
//! their files only. A new scenario then needs no C++ at all: a YAML file and
//! its line in @c plugin.yaml.
//!
//! @code
//! using TidyRoom = robotik::LogicPlugin<TidyScenario, "robotik.tidy_room">;
//! ROBOTIK_EXPORT_PLUGIN(TidyRoom)
//! @endcode
//!
//! A plugin with several logics, a menu or a panel derives from
//! @ref ScenarioPlugin.
//! @tparam Logic A @ref ScenarioLogic built without argument.
//! @tparam ID The @c plugin.id of @c plugin.yaml.
// ****************************************************************************
template <std::derived_from<ScenarioLogic> Logic, PluginId ID>
class LogicPlugin final: public ScenarioPlugin
{
public:

    LogicPlugin() : ScenarioPlugin(robotik::logic<Logic>()) {}

    //! @return The id of the plugin.
    static PluginInfo describe()
    {
        return { .id = ID.text };
    }
};

//! Glue behind @ref ROBOTIK_EXPORT_PLUGIN. Not for plugin code.

} // namespace robotik

// The C functions of the plugin, made from the classes above.
#include "RobotIK/Simulation/Package/Plugin/PluginExport.hpp"
