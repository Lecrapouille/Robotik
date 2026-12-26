// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "App.hpp"

#include "SimulatorDisplay.hpp"

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include "Compages/World/Components/Camera.hpp"
#include "Compages/World/Controllers/Controls.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Common/Math.hpp"

#include <array>
#include <fstream>
#include <iostream>
#include <iterator>

//! Period of a step of the simulation (s).
#define SIMULATOR_DT_S 0.01
//! Most steps in one frame of the window.
#define SIMULATOR_MAX_STEPS_PER_FRAME 8

// -----------------------------------------------------------------------------
//! The text of a file, or empty when it cannot be read.
static std::string readText(std::filesystem::path const& p_path)
{
    std::ifstream file(p_path);
    if (!file)
    {
        return {};
    }
    return std::string(std::istreambuf_iterator<char>(file),
                       std::istreambuf_iterator<char>());
}

// -----------------------------------------------------------------------------
void JointHistory::clear()
{
    time.clear();
    position.clear();
    velocity.clear();
    acceleration.clear();
    effort.clear();
    jerk.clear();
    reference_position.clear();
    reference_velocity.clear();
    reference_acceleration.clear();
    head = 0;
    count = 0;
}

// -----------------------------------------------------------------------------
std::size_t JointHistory::latest() const
{
    if (count == 0)
    {
        return CAPACITY;
    }
    return (head + count - 1U) % CAPACITY;
}

// -----------------------------------------------------------------------------
robotik::RobotRuntime& shownRuntime(App& p_app)
{
    robotik::RoboticCell& cell = p_app.simulation->cell();
    // A cell without robot (a station of sensors): its devices, a robot
    // without joints, are what the robot panels show.
    if (cell.runtimes().empty())
    {
        return cell.getDevices();
    }
    return cell.requireRuntime(p_app.ui.robot);
}

// -----------------------------------------------------------------------------
robotik::RobotScene& shownScene(App& p_app)
{
    return p_app.simulation->cell().getScene(shownRuntime(p_app));
}

// -----------------------------------------------------------------------------
robotik::Robot& shownRobot(App& p_app)
{
    return shownRuntime(p_app).robot();
}

// -----------------------------------------------------------------------------
void JointHistory::record(robotik::Robot const& p_robot,
                          robotik::Seconds p_time)
{
    // The buffers, made again for another robot (another count of joints).
    robotik::JointSet const& joints = p_robot.getJoints();
    std::size_t const size = joints.countJoints();
    if (position.size() != size || time.size() != CAPACITY)
    {
        clear();
        time.assign(CAPACITY, 0.0F);
        position.assign(size, std::vector<float>(CAPACITY, 0.0F));
        velocity.assign(size, std::vector<float>(CAPACITY, 0.0F));
        acceleration.assign(size, std::vector<float>(CAPACITY, 0.0F));
        effort.assign(size, std::vector<float>(CAPACITY, 0.0F));
        jerk.assign(size, std::vector<float>(CAPACITY, 0.0F));
        reference_position.assign(size, std::vector<float>(CAPACITY, 0.0F));
        reference_velocity.assign(size, std::vector<float>(CAPACITY, 0.0F));
        reference_acceleration.assign(size, std::vector<float>(CAPACITY, 0.0F));
    }
    // One sample per time: a frame without a step adds nothing.
    std::size_t const previous = latest();
    float const now = static_cast<float>(p_time.value());
    if (previous != CAPACITY && now <= time[previous])
    {
        return;
    }
    // Time since the previous sample, for the derivatives (0: none yet).
    float const dt = previous != CAPACITY ? now - time[previous] : 0.0F;

    // The slot: the next free one, or the oldest once the ring is full.
    std::size_t slot = 0;
    if (count < CAPACITY)
    {
        slot = (head + count) % CAPACITY;
        ++count;
    }
    else
    {
        slot = head;
        head = (head + 1U) % CAPACITY;
    }
    // The measures, then the acceleration and the jerk by differences.
    time[slot] = now;
    for (robotik::JointId id = 0; id < size; ++id)
    {
        float const speed = static_cast<float>(joints.getVelocity(id));
        position[id][slot] = static_cast<float>(joints.getPosition(id));
        velocity[id][slot] = speed;
        effort[id][slot] = static_cast<float>(joints.getEffort(id));
        float const accel =
            dt > 0.0F ? (speed - velocity[id][previous]) / dt : 0.0F;
        acceleration[id][slot] = accel;
        jerk[id][slot] =
            dt > 0.0F ? (accel - acceleration[id][previous]) / dt : 0.0F;

        // The reference of the loop, or the measure when the mode has none.
        robotik::JointMode const mode = joints.getMode(id);
        bool const track = mode == robotik::JointMode::Track;
        reference_position[id][slot] =
            robotik::isPositionMode(mode)
                ? static_cast<float>(joints.getTarget(id))
                : position[id][slot];
        reference_velocity[id][slot] =
            track ? static_cast<float>(joints.getReferenceVelocity(id))
            : mode == robotik::JointMode::Velocity
                ? static_cast<float>(joints.getTarget(id))
                : speed;
        reference_acceleration[id][slot] =
            track ? static_cast<float>(joints.getReferenceAcceleration(id))
                  : accel;
    }
}

// -----------------------------------------------------------------------------
std::string JointHistory::saveCsv(robotik::JointSet const& p_joints,
                                  std::filesystem::path const& p_path) const
{
    std::ofstream file(p_path);
    if (!file)
    {
        return "cannot write " + p_path.string();
    }
    static constexpr char const* COLUMNS[] = { "position",
                                               "velocity",
                                               "acceleration",
                                               "jerk",
                                               "effort",
                                               "reference_position",
                                               "reference_velocity",
                                               "reference_acceleration" };
    std::vector<std::vector<float>> const* const SERIES[] = {
        &position,
        &velocity,
        &acceleration,
        &jerk,
        &effort,
        &reference_position,
        &reference_velocity,
        &reference_acceleration
    };
    // Header: time, then one column per joint and quantity.
    std::size_t const size = std::min(p_joints.countJoints(), position.size());
    file << "time";
    for (robotik::JointId id = 0; id < size; ++id)
    {
        for (char const* column : COLUMNS)
        {
            file << ',' << p_joints.getName(id) << '.' << column;
        }
    }
    file << '\n';

    // One line per sample, the oldest first.
    for (std::size_t i = 0; i < count; ++i)
    {
        std::size_t const slot = (head + i) % CAPACITY;
        file << time[slot];
        for (robotik::JointId id = 0; id < size; ++id)
        {
            for (auto const* series : SERIES)
            {
                file << ',' << (*series)[id][slot];
            }
        }
        file << '\n';
    }
    return file ? std::string() : "write failed: " + p_path.string();
}

// -----------------------------------------------------------------------------
//! Prints the end of a run on the console: the skills that did not succeed,
//! the failed assertions, then one line with the verdict.
static void report(robotik::Simulation const& p_simulation)
{
    // The skills that failed, were refused or cancelled, and why.
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    robotik::ResourceManager const& resources =
        p_simulation.cell().getResources();
    for (robotik::SkillRun const& run : skills.trace())
    {
        if (run.state == robotik::SkillState::Succeeded)
        {
            continue;
        }
        std::cout << "  " << run.start.value() << " s "
                  << skills.name(run.skill) << ' '
                  << robotik::toString(run.state) << ' '
                  << robotik::toString(run.reason)
                  << (run.blocker != robotik::NO_RESOURCE
                          ? " " + resources.getName(run.blocker)
                          : "")
                  << '\n';
    }
    // The failed assertions, and the count of the passed ones.
    std::size_t passed = 0;
    auto const& checks = p_simulation.checks();
    for (robotik::Check const& check : checks)
    {
        passed += robotik::accepted(check) ? 1U : 0U;
        if (check.verdict == robotik::Check::Verdict::Failed)
        {
            std::cout << "  failed " << check.text << ' ' << check.detail
                      << '\n';
        }
    }
    std::cout << "Run " << robotik::toString(p_simulation.outcome())
              << " seed=" << p_simulation.seed().value
              << " time=" << p_simulation.time().value()
              << " s checks=" << passed << '/' << checks.size() << std::endl;
}

// -----------------------------------------------------------------------------
App::~App()
{
    // The members go in reverse order: the session, declared first, would
    // disconnect from the signals of a simulation already freed.
    closeSimulation();
}

// -----------------------------------------------------------------------------
void App::closeSimulation()
{
    // The plugin stops listening first, then the simulation goes, then the
    // plugin library. Each call does nothing when there is nothing to do.
    plugins.stop();
    plugins.detach();
    external_session.reset();
    simulation.reset();
    plugins.release();
}

// -----------------------------------------------------------------------------
void App::forgetRun()
{
    history.clear();
    ui.manual_faults.clear();
    ui.timeline_memory = {};
    m_lag = robotik::Seconds(0.0);
    m_reported = false;
}

// -----------------------------------------------------------------------------
void App::forgetScenario(bool p_keep_tool)
{
    // The texts of the files shown by the panels.
    error.clear();
    scenario_title.clear();
    scenario_text.clear();
    world_path.clear();
    world_text.clear();
    tree_text.clear();
    grafcet_text.clear();
    owns_clock = false;
    forgetRun();

    // What the panels remember of the run.
    ui.realtime_factor = 0.0F;
    ui.fault_pick.clear();
    ui.planner_record = -1;
    ui.planner_saved.clear();
    ui.graph_seen.clear();
    ui.held_detections.clear();
    ui.held_at = -1.0;
    ui.graph_tree = false;
    ui.grafcet_views.reset();
    ui.grafcet_file.reset();
    ui.flowshop.reset();
    ui.chat_text.clear();
    // Names of another scenario mean nothing here.
    ui.selection = {};
    ui.pinned = {};

    // The teach pendant, and the tool chosen by hand unless it is kept
    // (the Teach Pendant panel mounts another tool by loading again).
    teach.manual = false;
    teach.pendant.clear();
    teach.pendant.setFrame({});
    teach.player = {};
    teach.save_status.clear();
    teach.markers.clear();
    teach.axes_made = false;
    if (!p_keep_tool)
    {
        tool_override = false;
        tool_override_name.clear();
        tool_override_robot.clear();
    }
}

// -----------------------------------------------------------------------------
void App::load(bool p_keep_tool)
{
    // Close the scenario shown, and forget what the panels kept of it.
    forgetScenario(p_keep_tool);
    closeSimulation();

    // A new world and its 3D view, drawn by the Scene panel.
    scene = nullptr;
    scene_view.reset();
    camera_pictures = {};
    world = std::make_unique<compages::world::World>();
    scene_view = std::make_unique<robotik::RenderedScene>(*world);
#ifdef ROBOTIK_FONTS_DIR
    scene_view->setFont(std::filesystem::path(ROBOTIK_FONTS_DIR) / "Roboto-Medium.ttf");
#endif
    if (ui.tool_path)
    {
        scene_view->setTrail(TOOL_PATH_FRAME);
    }
    scene = &scene_view->getScene();
    view_camera = scene_view->getViewCamera();

    // Each failure below keeps its reason in @c error (the panels show it)
    // and leaves no simulation.
    auto const fail = [this](std::string const& p_why)
    {
        error = p_why;
        closeSimulation();
    };
    try
    {
        // The plugin package of the scenario.
        scenario_text = readText(scenario_path);
        if (plugins.catalog().packages().empty())
        {
            plugins.scan();
        }
        robotik::PluginMatch const matched =
            plugins.catalog().matchScenario(scenario_path);
        if (matched.scenario != nullptr)
        {
            scenario_title = matched.scenario->name;
        }
        if (matched.package != nullptr && matched.package->graphics)
        {
            // The package draws with an API this host does not offer.
            fail("this graphics demo has no viewer");
            return;
        }
        // Prepared first: a package opened by its path brings its own asset
        // pack, which the world may use.
        robotik::PluginPrepare const prepared = plugins.prepare(scenario_path);
        if (prepared != robotik::PluginPrepare::Ready)
        {
            fail(plugins.error().empty() ? "scenario is not a demo package"
                                         : plugins.error());
            return;
        }
        // The files, with the language model chosen in the Model list of
        // the Conversation panel.
        robotik::Result<robotik::ScenarioSource> source =
            robotik::loadScenarioSource(scenario_path);
        if (!source)
        {
            fail(source.error());
            return;
        }
        source.value().llm = llm;
        robotik::Result<robotik::Scenario> loaded =
            robotik::readScenario(source.value(), plugins.assets());
        if (!loaded)
        {
            fail(loaded.error());
            return;
        }

        // The texts the Files panel shows.
        robotik::Scenario scenario = loaded.take();
        world_path = source.value().world_file;
        world_text = readText(world_path);
        tree_text = readText(scenario.mission.controller.behavior_tree);
        if (scenario.mission.controller.grafcet)
        {
            grafcet_text = readText(scenario.mission.controller.grafcet->file);
        }

        // The tool chosen in the Teach Pendant panel, instead of the one of
        // the world file.
        if (tool_override)
        {
            if (robotik::Result<void> mounted = robotik::mountTool(
                    scenario.cell, tool_override_name, tool_override_robot);
                !mounted)
            {
                fail(mounted.error());
                return;
            }
        }

        // The simulation, and the plugin that listens to it.
        owns_clock = plugins.ownsClock();
        scenario_title = plugins.scenarioName();
        simulation = std::make_unique<robotik::Simulation>(
            *world, std::move(scenario), plugins.logic());
        plugins.attach(simulation.get());
        if (plugins.start() != ROBOTIK_PLUGIN_OK)
        {
            fail(plugins.error().empty() ? "plugin start failed"
                                         : plugins.error());
            return;
        }
    }
    catch (std::exception const& failure)
    {
        // A mistake in the code of a plugin (a name it requires).
        fail(failure.what());
        return;
    }

    // A scenario where people talk to the robot opens the conversation.
    if (simulation->mission().findDialog() != nullptr)
    {
        ui.panels[static_cast<std::size_t>(PanelKind::Conversation)] = true;
    }
    // The panels of one robot show the first one of the file until the
    // operator chooses another (Joints panel).
    if (simulation->cell().findRobot(ui.robot) == nullptr)
    {
        ui.robot = simulation->cell().robots().empty()
                       ? std::string()
                       : simulation->cell().robots().front()->getId();
    }
    if (ui.workspace == Workspace::Robot && !ui.robot.empty())
    {
        ui.selection = { SelectionKind::Robot, ui.robot };
    }

    // The plots start with the first joint; the panels of the plugin dock
    // themselves at the next frame.
    seed = simulation->seed().value;
    ui.plotted.assign(shownRobot(*this).getJoints().countJoints(), false);
    if (!ui.plotted.empty())
    {
        ui.plotted.front() = true;
    }
    ui.place_plugin_panels = true;
    ui.focus_plugin_panel = true;
    history.record(shownRobot(*this), simulation->time());
    connectExternal();

    // The view watches the simulation before its first step: the robot
    // cameras of a sensed scenario get their pictures from it. The camera
    // looks from the framing of the package (host.view of plugin.yaml).
    robotik::SceneFeed& feed = simulation->cell().getFeed();
    feed.setFraming(robotik::framingOf(plugins.catalog().matchScenario(scenario_path).package));
    scene_view->attach(feed);
    if (robotik::Result<void> uploaded = scene_view->upload(); !uploaded)
    {
        error = uploaded.error();
    }
    playing = false;
}

// -----------------------------------------------------------------------------
void App::reset(std::uint64_t p_seed)
{
    if (!simulation)
    {
        return;
    }
    seed = p_seed;
    forgetRun();
    simulation->reset(robotik::Seed{ p_seed });
    history.record(shownRobot(*this), simulation->time());
    // Replay (or a new seed) means: run it again, even from a pause.
    playing = true;
}

// -----------------------------------------------------------------------------
void App::advance(robotik::Seconds p_elapsed)
{
    if (!simulation)
    {
        return;
    }
    double const before = simulation->time().value();
    step(p_elapsed);
    if (simulation)
    {
        // The plots, and the speed of the run against the wall clock
        // (smoothed; zero while paused).
        history.record(shownRobot(*this), simulation->time());
        if (playing && p_elapsed > robotik::Seconds(0.0))
        {
            float const rate = static_cast<float>(
                (simulation->time().value() - before) / p_elapsed.value());
            ui.realtime_factor = 0.9F * ui.realtime_factor + 0.1F * rate;
        }
        else
        {
            ui.realtime_factor = 0.0F;
        }
    }
}

// -----------------------------------------------------------------------------
void App::connectExternal()
{
    if (!external_port)
    {
        return;
    }
    if (simulation->cell().external() == nullptr)
    {
        error = "--external: the scenario is not played by another "
                "simulator; give it physics: { backend: external }";
        return;
    }
#ifdef ROBOTIK_HAS_HOST
    // One socket for the whole program, opened at the first scenario.
    if (!external_server)
    {
        auto server = std::make_unique<robotik::ExternalServer>();
        if (robotik::Result<void> listened = server->listen(*external_port);
            !listened)
        {
            error = "--external: " + listened.error();
            return;
        }
        std::cerr << "robotik-sim: listening on port " << server->port()
                  << std::endl;
        external_server = std::move(server);
    }
    openExternalSession();
    // The other simulator sets the pace: the view follows its messages.
    playing = true;
#else
    error = "--external: this build has no network";
#endif
}

#ifdef ROBOTIK_HAS_HOST
// -----------------------------------------------------------------------------
std::optional<std::string> App::answerRunRequest(std::string const& p_line)
{
    // Only "runs" and "next" of JSON-RPC 2.0 are answered here; the session
    // answers the other methods.
    robotik::Result<robotik::ConfigNode> const parsed =
        robotik::ConfigNode::parse(p_line);
    if (!parsed || !parsed.value().isMap() ||
        parsed.value().text("jsonrpc") != "2.0")
    {
        return std::nullopt;
    }
    robotik::ConfigNode const& request = parsed.value();
    std::string const method = request.text("method");
    if (method != "runs" && method != "next")
    {
        return std::nullopt;
    }

    // The scenario is the single run of the session: "runs" lists it,
    // "next" announces it once, then says that none is left.
    robotik::ConfigNode const& params = request.at("params");
    std::string result;
    if (method == "runs")
    {
        result = "{\"runs\": [" +
                 robotik::describeRun(*simulation, "default", 0U, 1U) + "]}";
    }
    else if (params.isMap() && params.has("index"))
    {
        robotik::Result<std::uint32_t> const index = params.count("index", 0U);
        if (index && index.value() == 0U)
        {
            result = robotik::announceRun(*simulation, "default", 0U, 1U);
        }
        run_announced = true;
    }
    else
    {
        result = run_announced
                     ? std::string("{\"run\": null}")
                     : robotik::announceRun(*simulation, "default", 0U, 1U);
        run_announced = true;
    }

    // A request without id is a notification: no answer.
    if (!request.has("id"))
    {
        return std::string();
    }
    std::string const id = robotik::jsonRpcId(request);
    return result.empty()
               ? robotik::jsonRpcError(id,
                                       robotik::ExternalSession::INVALID_PARAMS,
                                       "no run of this index: there is 1 run")
               : robotik::jsonRpcResult(id, result);
}
#endif

// -----------------------------------------------------------------------------
void App::stepExternal()
{
#ifdef ROBOTIK_HAS_HOST
    // The messages received since the last frame, in order.
    for (std::string const& line : external_server->receive())
    {
        client_left = false;
        if (std::optional<std::string> const answer = answerRunRequest(line))
        {
            if (!answer->empty())
            {
                external_server->send(*answer);
            }
            continue;
        }
        std::string const answer = external_session->handle(line);
        if (!external_session->running())
        {
            break;
        }
        if (!answer.empty())
        {
            external_server->send(answer);
        }
    }

    // The other simulator quit or left: wait for the next client, on a new
    // session (it starts with a reset).
    if (!external_session->running() || external_server->takeDisconnected())
    {
        // A quit is followed by the end of the connection: say it once.
        bool const said = client_left;
        client_left = true;
        if (exit_with_client)
        {
            close_requested = true;
        }
        else if (!said)
        {
            std::cerr << "robotik-sim: the other simulator ended the session; "
                         "close the window to exit, or wait for the next "
                         "client"
                      << std::endl;
        }
        openExternalSession();
    }

    // The end of a run is printed once; a reset of the other simulator
    // starts a new run, reported in turn.
    m_reported = m_reported && simulation->finished();
    end_notice_dismissed = end_notice_dismissed && simulation->finished();
    if (simulation->finished() && !m_reported)
    {
        m_reported = true;
        report(*simulation);
    }
#endif
}

// -----------------------------------------------------------------------------
void App::openExternalSession()
{
    // Each step the other simulator asks moves the plugin and the plots too.
    run_announced = false;
    external_session = std::make_unique<robotik::ExternalSession>(
        *simulation,
        [this](robotik::Seconds p_dt)
        {
            simulation->step(p_dt);
            plugins.afterStep(p_dt);
            history.record(shownRobot(*this), simulation->time());
        });
}

// -----------------------------------------------------------------------------
void App::stepFixed()
{
    // Manual mode: the trajectory of the Teach Pendant moves the robot.
    robotik::Seconds const dt(SIMULATOR_DT_S);
    if (teach.manual)
    {
        teach.player.update(shownRobot(*this), dt);
    }
    simulation->step(dt);
    plugins.afterStep(dt);
    history.record(shownRobot(*this), simulation->time());
}

// -----------------------------------------------------------------------------
bool App::reportProgress()
{
    if (int const second = static_cast<int>(simulation->time().value());
        progress && second != progress_second)
    {
        progress_second = second;
        std::cout << "time " << second << " s" << std::endl;
    }
    if (!simulation->finished() || m_reported)
    {
        return false;
    }
    m_reported = true;
    report(*simulation);
    return true;
}

// -----------------------------------------------------------------------------
void App::step(robotik::Seconds p_elapsed)
{
    // Another simulator sets the pace: play its messages.
    if (external_session)
    {
        stepExternal();
        return;
    }

    // A plugin that owns the clock steps the simulation itself.
    if (owns_clock)
    {
        if (step_once)
        {
            step_once = false;
            plugins.afterStep(robotik::Seconds(SIMULATOR_DT_S));
        }
        else if (!playing)
        {
            plugins.setPaused(true);
            m_lag = robotik::Seconds(0.0);
        }
        else
        {
            plugins.setPaused(false);
            plugins.afterStep(robotik::allowedTime(pace(), p_elapsed));
        }
        // The plugin says what follows the end: a robot may still fall.
        (void)reportProgress();
        seed = simulation->seed().value;
        return;
    }

    // The run is over: print it once and freeze the scene on its last
    // state. Manual mode (Joints, Teach Pendant) still moves the robot.
    if (reportProgress())
    {
        playing = false;
    }

    // The Step button: one period, even while paused.
    if (step_once)
    {
        step_once = false;
        stepFixed();
        return;
    }

    // Paused. In Manual mode the mission is suspended but the robot is live:
    // the operator moves it without pressing Play.
    if (!playing && !teach.manual)
    {
        plugins.setPaused(true);
        m_lag = robotik::Seconds(0.0);
        return;
    }
    plugins.setPaused(false);

    // The robot loads its language model before its job: the clock starts
    // when the model is ready (LlmSpec::warm_up).
    robotik::MissionDialog const* const dialog =
        simulation->mission().findDialog();
    if (dialog != nullptr && !dialog->isReady())
    {
        m_lag = robotik::Seconds(0.0);
        return;
    }

    // The time to simulate in this frame. A real language model thinks in
    // wall time: the run follows the wall clock at x1 meanwhile, whatever
    // the speed chosen. Manual mode runs at the wall speed.
    bool const wall_time =
        playing && dialog != nullptr && dialog->isThinkingInWallTime();
    robotik::Pacer const manual{ robotik::Pacer::Mode::RealTime, 1.0 };
    m_lag += wall_time ? p_elapsed
                       : robotik::allowedTime(playing ? pace() : manual,
                                              p_elapsed);

    // Fixed periods for that time, at most a few per frame: a slow frame
    // drops the time it cannot catch up instead of piling it up.
    int steps = 0;
    while (m_lag >= robotik::Seconds(SIMULATOR_DT_S) &&
           steps < SIMULATOR_MAX_STEPS_PER_FRAME)
    {
        stepFixed();
        m_lag -= robotik::Seconds(SIMULATOR_DT_S);
        ++steps;
    }
    if (steps == SIMULATOR_MAX_STEPS_PER_FRAME)
    {
        m_lag = robotik::Seconds(0.0);
    }
}
