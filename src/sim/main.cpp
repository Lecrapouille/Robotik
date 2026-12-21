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
#    include <optional>
#endif
#ifdef ROBOTIK_HAS_LLM_HTTP
#    include "HttpLanguageModels.hpp"
#endif

#include <filesystem>
#include <iostream>
#include <string>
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

// -----------------------------------------------------------------------------
int main(int argc, char** argv)
{
#ifdef ROBOTIK_HAS_LLM_HTTP
    // The x.llm.yaml of the providers openai and anthropic; the web page
    // keeps the scripted model.
    robotik::addHttpLanguageModels();
#endif
#ifdef ROBOTIK_HAS_HOST
    // robotik-sim --headless <file> [options of robotik-run]: the same run
    // as robotik-run, without a window (CI, a machine without a screen).
    std::vector<char*> headless{ argv[0] };
    bool without_window = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--headless")
        {
            without_window = true;
        }
        else
        {
            headless.push_back(argv[i]);
        }
    }
    if (without_window)
    {
        // Without a window, but with the pictures of the cameras a sensed
        // scenario asks for: an OpenGL context without a screen (EGL),
        // opened at the first run. Without one, each run is headless, and a
        // sensed scenario says that it needs pictures.
        std::optional<robotik::OffscreenGpu> gpu;
        bool tried = false;
        robotik::Watcher offscreen =
            [&gpu, &tried](robotik::StandaloneSimulation& p_opened) -> std::shared_ptr<void>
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
            auto view = std::make_shared<robotik::RenderedScene>(p_opened.getWorld(),
                                                                 robotik::RenderedScene::Options{});
            view->attach(p_opened.getFeed());
            return view;
        };
        int const code = robotik::host::runHeadless(static_cast<int>(headless.size()),
                                                    headless.data(),
                                                    "robotik-sim --headless",
                                                    std::move(offscreen));
        return code;
    }
#endif

    Window window;
    if (!window.open())
    {
        std::cerr << "Cannot open an OpenGL 4.5 window\n";
        return 1;
    }

    App app;
    app.plugins.scan();
    // robotik-sim [scenario] [--screenshot file.png] [--screenshot-ui
    // file.png] [--at seconds] [--workspace plugin|robot|mission|autonomy]
    // [--select skill:<name>|resource:<name>|robot:<id>|object:<name>]
    // [--maximize <view>] [--view <view>] [--external port]
    // [--exit-with-client] [--llm name], view: scene|camera|timeline|plots|tree|planner|
    // graph|events (--view opens and focuses the editor; --external: another
    // simulator plays the scenario; --exit-with-client: exit when it ends its
    // session, with 0 when every assertion passed, 2 otherwise)
    std::string select;
    std::optional<Workspace> preset;
    std::optional<PanelKind> view;
    std::optional<PanelKind> maximized;
    bool tree_requested = false;
    for (int i = 1; i < argc; ++i)
    {
        std::string const argument = argv[i];
        if (argument == "--screenshot" && i + 1 < argc)
        {
            app.screenshot = argv[++i];
        }
        else if (argument == "--screenshot-ui" && i + 1 < argc)
        {
            app.screenshot_ui = argv[++i];
        }
        else if (argument == "--maximize" && i + 1 < argc)
        {
            std::string const name = argv[++i];
            maximized = viewNamed(name);
            tree_requested = name == "tree";
        }
        else if (argument == "--view" && i + 1 < argc)
        {
            std::string const name = argv[++i];
            view = viewNamed(name);
            tree_requested = name == "tree";
        }
        else if (argument == "--select" && i + 1 < argc)
        {
            select = argv[++i];
        }
        else if (argument == "--workspace" && i + 1 < argc)
        {
            std::string const name = argv[++i];
            app.ui.workspace = name == "plugin"  ? Workspace::Plugin
                               : name == "robot" ? Workspace::Robot
                               : name == "autonomy"
                                   ? Workspace::Autonomy
                                   : Workspace::SimulatedMission;
            preset = app.ui.workspace;
        }
        else if (argument == "--at" && i + 1 < argc)
        {
            app.screenshot_at = std::stod(argv[++i]);
        }
        else if (argument == "--external" && i + 1 < argc)
        {
            unsigned long const port = std::stoul(argv[++i]);
            if (port > 65535UL)
            {
                std::cerr << "--external: no TCP port " << port << '\n';
                return 1;
            }
            app.external_port = static_cast<unsigned short>(port);
        }
        else if (argument == "--llm" && i + 1 < argc)
        {
            // The language model of every dialog, as the Model list of the
            // Conversation panel.
            app.llm = argv[++i];
        }
        else if (argument == "--exit-with-client")
        {
            app.exit_with_client = true;
        }
        else
        {
            app.scenario_path = std::filesystem::path(argument);
        }
    }
#if !defined(__EMSCRIPTEN__) || defined(EXAEQUOS)
    // The browser page opens on the plugin list. A scenario given on the
    // command line is still loaded, below.
    if (app.scenario_path.empty())
    {
        for (robotik::PluginPackage const& package :
             app.plugins.catalog().packages())
        {
            for (robotik::PluginScenario const& scenario : package.scenarios)
            {
                if (scenario.id == "pick_and_place")
                {
                    app.scenario_path = scenario.file;
                }
            }
        }
    }
#endif
    if (!app.scenario_path.empty())
    {
        app.load();
        // Another simulator waits for the port: tell it why there is none.
        if (app.external_port && !app.error.empty())
        {
            std::cerr << "robotik-sim: " << app.error << '\n';
            return 1;
        }
        // --select: what the Inspector shows first (load clears it).
        if (std::size_t const colon = select.find(':');
            colon != std::string::npos)
        {
            std::string const kind = select.substr(0, colon);
            app.ui.selection = { kind == "skill"      ? SelectionKind::Skill
                                 : kind == "resource" ? SelectionKind::Resource
                                 : kind == "object"   ? SelectionKind::Object
                                                      : SelectionKind::Robot,
                                 select.substr(colon + 1) };
        }
        // A picture of the run: play it until the time of the picture.
        app.playing =
            app.playing ||
            ((!app.screenshot.empty() || !app.screenshot_ui.empty()) &&
             app.screenshot_at > 0.0);
    }
    // Command-line choices take precedence over saved visibility and preset.
    initializePanelSettings(app);
    if (ImGui::GetIO().IniFilename != nullptr)
        ImGui::LoadIniSettingsFromDisk(ImGui::GetIO().IniFilename);
    // A workspace argument is an explicit request for its default editors.
    if (preset)
    {
        app.ui.workspace = *preset;
        app.ui.panels = defaultPanels(*preset);
        app.ui.reset_layout = true;
    }
    if (!app.screenshot.empty())
        showPanel(app, PanelKind::Scene);
    app.ui.graph_tree = tree_requested;
    if (view)
        showPanel(app, *view);
    if (maximized)
    {
        showPanel(app, *maximized);
        toggleMaximized(app, panelName(*maximized));
    }
    runMainLoop(window, app);
    if (!app.error.empty())
    {
        return 1;
    }
    // As robotik-run: 2 when a finished run of the other simulator failed.
    bool const failed = app.exit_with_client && app.simulation &&
                        app.simulation->finished() &&
                        !app.simulation->passed();
    return failed ? 2 : 0;
}
