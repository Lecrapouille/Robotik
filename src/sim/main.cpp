// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "App.hpp"
#include "MainLoop.hpp"
#include "Ui.hpp"
#include "Window.hpp"

#ifdef ROBOTIK_HAS_HOST
#    include "Headless.hpp"
#    include "RobotIK/Viewer/OffscreenGpu.hpp"
#    include "RobotIK/Viewer/RenderedScene.hpp"
#endif
#ifdef ROBOTIK_HAS_LLM_HTTP
#    include "HttpLanguageModels.hpp"
#endif
#ifdef ROBOTIK_HAS_PROLOG
#    include "PrologRules.hpp"
#endif

#include <charconv>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

// -----------------------------------------------------------------------------
//! The view named on the command line; the 3D scene for an unknown name.
static PanelKind viewNamed(std::string const& p_name)
{
    return p_name == "camera"      ? PanelKind::Cameras
           : p_name == "timeline"  ? PanelKind::Timeline
           : p_name == "plots"     ? PanelKind::Plots
           : p_name == "tree"      ? PanelKind::Graph
           : p_name == "planner"   ? PanelKind::Planner
           : p_name == "graph"     ? PanelKind::Graph
           : p_name == "events"    ? PanelKind::Events
           : p_name == "inspector" ? PanelKind::Inspector
           : p_name == "flowshop"  ? PanelKind::Flowshop
                                   : PanelKind::Scene;
}

// ****************************************************************************
//! What the command line asks of the panels, applied once the window and
//! the saved layout are ready. The rest goes straight into App.
// ****************************************************************************
struct PanelRequest
{
    //! --select kind:name: what the Inspector shows first.
    std::string select;
    //! --workspace: its default editors, instead of the saved ones.
    std::optional<Workspace> preset;
    //! --view: an editor to open and focus.
    std::optional<PanelKind> view;
    //! --maximize: an editor to open over the whole window.
    std::optional<PanelKind> maximized;
    //! --view tree or --maximize tree: the execution graph shows the tree.
    bool tree = false;
    //! --play: the run starts at once.
    bool play = false;
};

#ifdef ROBOTIK_HAS_HOST
// -----------------------------------------------------------------------------
//! robotik-sim --headless <file> [options of robotik-run]: the same run as
//! robotik-run, without a window (CI, a machine without a screen).
//! @return The exit code of robotik-run, or nothing without --headless.
static std::optional<int> runWithoutWindow(int argc, char** argv)
{
    // The arguments of robotik-run: all but --headless.
    std::vector<char*> arguments{ argv[0] };
    bool asked = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--headless")
        {
            asked = true;
        }
        else
        {
            arguments.push_back(argv[i]);
        }
    }
    if (!asked)
    {
        return std::nullopt;
    }

    // The pictures of the cameras a sensed scenario asks for: an OpenGL
    // context without a screen (EGL), opened at the first run that needs it.
    // Without one, each run is headless, and a sensed scenario says that it
    // needs pictures.
    std::optional<robotik::OffscreenGpu> gpu;
    bool tried = false;
    robotik::Watcher offscreen =
        [&gpu, &tried](
            robotik::StandaloneSimulation& p_opened) -> std::shared_ptr<void>
    {
        // A scenario that reads no picture needs no OpenGL.
        if (p_opened.getFeed().getCameras().empty())
        {
            return nullptr;
        }
        if (!tried)
        {
            tried = true;
            if (auto opened = robotik::OffscreenGpu::open(); opened)
            {
                gpu.emplace(opened.take());
            }
            else
            {
                std::cerr << "robotik-sim --headless: no camera picture ("
                          << opened.error() << ")\n";
            }
        }
        if (!gpu)
        {
            return nullptr;
        }
        auto view =
            std::make_shared<robotik::RenderedScene>(p_opened.getWorld());
        view->attach(p_opened.getFeed());
        return view;
    };
    return robotik::host::runHeadless(static_cast<int>(arguments.size()),
                                      arguments.data(),
                                      "robotik-sim --headless",
                                      std::move(offscreen));
}
#endif

// -----------------------------------------------------------------------------
//! Reads the command line into @p p_app and @p p_request:
//! robotik-sim [scenario] [--screenshot file.png] [--screenshot-ui file.png]
//! [--at seconds] [--workspace plugin|robot|mission|autonomy]
//! [--select skill:<name>|resource:<name>|robot:<id>|object:<name>]
//! [--maximize <view>] [--view <view>] [--external port]
//! [--exit-with-client] [--llm name] [--play]
//! [--progress]
//! where scenario is a file, or the id of a scenario of a plugin,
//! with view: scene|camera|timeline|plots|tree|planner|graph|events|
//! inspector|flowshop. --external: another simulator plays the scenario;
//! --exit-with-client: exit when it ends its session, with 0 when every
//! assertion passed, 2 otherwise.
//! @return False on a wrong value (the reason is printed).
static bool
readCommandLine(int argc, char** argv, App& p_app, PanelRequest& p_request)
{
    for (int i = 1; i < argc; ++i)
    {
        std::string const argument = argv[i];
        bool const valued = i + 1 < argc;
        if (argument == "--screenshot" && valued)
        {
            p_app.screenshot = argv[++i];
        }
        else if (argument == "--screenshot-ui" && valued)
        {
            p_app.screenshot_ui = argv[++i];
        }
        else if (argument == "--at" && valued)
        {
            std::string_view const text = argv[++i];
            auto const [end, error] = std::from_chars(
                text.data(), text.data() + text.size(), p_app.screenshot_at);
            if (error != std::errc{} || end != text.data() + text.size())
            {
                std::cerr << "--at: '" << text << "' is no time in seconds\n";
                return false;
            }
        }
        else if ((argument == "--maximize" || argument == "--view") && valued)
        {
            std::string const name = argv[++i];
            (argument == "--view" ? p_request.view : p_request.maximized) =
                viewNamed(name);
            p_request.tree = name == "tree";
        }
        else if (argument == "--select" && valued)
        {
            p_request.select = argv[++i];
        }
        else if (argument == "--workspace" && valued)
        {
            std::string const name = argv[++i];
            p_request.preset = name == "plugin"  ? Workspace::Plugin
                               : name == "robot" ? Workspace::Robot
                               : name == "autonomy"
                                   ? Workspace::Autonomy
                                   : Workspace::SimulatedMission;
            // Before the load: it selects the robot in the Robot workspace.
            p_app.ui.workspace = *p_request.preset;
        }
        else if (argument == "--external" && valued)
        {
            std::string_view const text = argv[++i];
            unsigned long port = 0UL;
            auto const [end, error] =
                std::from_chars(text.data(), text.data() + text.size(), port);
            if (error != std::errc{} || end != text.data() + text.size() ||
                port > 65535UL)
            {
                std::cerr << "--external: no TCP port " << text << '\n';
                return false;
            }
            p_app.external_port = static_cast<unsigned short>(port);
        }
        else if (argument == "--llm" && valued)
        {
            // The language model of every dialog, as the Model list of the
            // Conversation panel.
            p_app.llm = argv[++i];
        }
        else if (argument == "--progress")
        {
            p_app.progress = true;
        }
        else if (argument == "--play")
        {
            p_request.play = true;
        }
        else if (argument == "--exit-with-client")
        {
            p_app.exit_with_client = true;
        }
        else
        {
            p_app.scenario_path = std::filesystem::path(argument);
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
//! @return The file of the scenario with this id in a plugin, or empty.
static std::filesystem::path fileOf(App const& p_app, std::string const& p_id)
{
    for (robotik::PluginPackage const& package :
         p_app.plugins.catalog().packages())
    {
        for (robotik::PluginScenario const& scenario : package.scenarios)
        {
            if (scenario.id == p_id)
            {
                return scenario.file;
            }
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
//! Loads the scenario of the command line, or the PickAndPlace demo on a
//! desktop (the browser page opens on the plugin list).
//! @return False when another simulator waits for a scenario that failed to
//!   load (it must hear why there is no port).
static bool loadFirstScenario(App& p_app, PanelRequest const& p_request)
{
#if !defined(__EMSCRIPTEN__) || defined(EXAEQUOS)
    if (p_app.scenario_path.empty())
    {
        p_app.scenario_path = fileOf(p_app, "pick_and_place");
    }
#endif
    // The id is enough: robotik-sim serve_coffee, or the address of the page.
    std::string const name = p_app.scenario_path.string();
    if (std::filesystem::path const file = fileOf(p_app, name);
        !file.empty() && !std::filesystem::exists(p_app.scenario_path))
    {
        p_app.scenario_path = file;
    }
    if (p_app.scenario_path.empty())
    {
        return true;
    }

    p_app.load();
    if (!p_app.error.empty())
    {
        std::cerr << "robotik-sim: " << p_app.error << '\n';
    }
    if (p_app.external_port && !p_app.error.empty())
    {
        return false;
    }

    // --select, after the load (it clears the selection).
    if (std::size_t const colon = p_request.select.find(':');
        colon != std::string::npos)
    {
        std::string const kind = p_request.select.substr(0, colon);
        p_app.ui.selection = { kind == "skill"      ? SelectionKind::Skill
                               : kind == "resource" ? SelectionKind::Resource
                               : kind == "object"   ? SelectionKind::Object
                                                    : SelectionKind::Robot,
                               p_request.select.substr(colon + 1) };
    }

    // A picture of the run: play it until the time of the picture.
    bool const picture =
        !p_app.screenshot.empty() || !p_app.screenshot_ui.empty();
    p_app.playing = p_app.playing || p_request.play ||
                    (picture && p_app.screenshot_at > 0.0);
    return true;
}

// -----------------------------------------------------------------------------
//! Opens the editors: the saved layout first, then what the command line
//! asks, which wins.
static void openPanels(App& p_app, PanelRequest const& p_request)
{
    // The layout and the visibility saved in simulator.ini.
    initializePanelSettings(p_app);
    if (ImGui::GetIO().IniFilename != nullptr)
    {
        ImGui::LoadIniSettingsFromDisk(ImGui::GetIO().IniFilename);
    }

    // A workspace argument is an explicit request for its default editors.
    if (p_request.preset)
    {
        p_app.ui.workspace = *p_request.preset;
        p_app.ui.panels = defaultPanels(*p_request.preset);
        p_app.ui.reset_layout = true;
    }

    // The editors named on the command line.
    if (!p_app.screenshot.empty())
    {
        showPanel(p_app, PanelKind::Scene);
    }
    p_app.ui.graph_tree = p_request.tree;
    if (p_request.view)
    {
        showPanel(p_app, *p_request.view);
    }
    if (p_request.maximized)
    {
        showPanel(p_app, *p_request.maximized);
        toggleMaximized(p_app, panelName(*p_request.maximized));
    }
}

// -----------------------------------------------------------------------------
int main(int argc, char** argv)
{
#ifdef ROBOTIK_HAS_LLM_HTTP
    // The x.llm.yaml of the providers openai and anthropic; the web page
    // keeps the scripted model.
    robotik::addHttpLanguageModels();
#endif
#ifdef ROBOTIK_HAS_PROLOG
    robotik::addPrologRules(); // planner.rules: x.pl
#endif

#ifdef ROBOTIK_HAS_HOST
    if (std::optional<int> const code = runWithoutWindow(argc, argv))
    {
        return *code;
    }
#endif

    // The window first: the scenario draws its view while it loads.
    Window window;
    if (!window.open())
    {
        std::cerr << "Cannot open an OpenGL 4.5 window\n";
        return 1;
    }

    // The plugins, the command line and the first scenario.
    App app;
    app.plugins.scan();
    PanelRequest request;
    if (!readCommandLine(argc, argv, app, request) ||
        !loadFirstScenario(app, request))
    {
        return 1;
    }
    openPanels(app, request);

    runMainLoop(window, app);

    // Exit code as robotik-run: 1 when the scenario did not load; 2 when a
    // finished run of the other simulator failed.
    if (!app.error.empty())
    {
        return 1;
    }
    bool const failed = app.exit_with_client && app.simulation &&
                        app.simulation->finished() && !app.simulation->passed();
    return failed ? 2 : 0;
}
