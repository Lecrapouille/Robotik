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

// -----------------------------------------------------------------------------
//! Limits of the camera rig: from a few centimetres to a few metres for a
//! robot cell, or what the package asks.
static void tuneViewRig(compages::world::World& p_world,
                        compages::world::Entity p_camera,
                        std::array<float, 2> const& p_distance)
{
    if (compages::world::Rig* rig =
            p_world.routines().find<compages::world::Rig>(p_camera))
    {
        rig->controller.min_distance = p_distance[0];
        rig->controller.max_distance = p_distance[1];
    }
}

#include <array>
#include <fstream>
#include <iostream>
#include <iterator>

#define SIMULATOR_DT_S 0.01
#define SIMULATOR_MAX_STEPS_PER_FRAME 8

// -----------------------------------------------------------------------------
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
    std::size_t const previous = latest();
    float const now = static_cast<float>(p_time.value());
    if (previous != CAPACITY && now <= time[previous])
    {
        return;
    }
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
    time[slot] = now;
    for (robotik::JointId id = 0; id < size; ++id)
    {
        float const speed = static_cast<float>(joints.getVelocity(id));
        position[id][slot] = static_cast<float>(joints.getPosition(id));
        velocity[id][slot] = speed;
        effort[id][slot] = static_cast<float>(joints.getEffort(id));
        float accel = 0.0F;
        if (previous != CAPACITY && now > time[previous])
        {
            accel = (speed - velocity[id][previous]) / (now - time[previous]);
        }
        acceleration[id][slot] = accel;
        float change = 0.0F;
        if (previous != CAPACITY && now > time[previous])
        {
            change =
                (accel - acceleration[id][previous]) / (now - time[previous]);
        }
        jerk[id][slot] = change;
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
static void report(robotik::Simulation const& p_simulation)
{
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
    plugins.stop();
    plugins.detach();
    external_session.reset();
    simulation.reset();
    logic.reset();
    plugins.release();
}

// -----------------------------------------------------------------------------
void App::load(bool p_keep_tool)
{
    error.clear();
    scenario_title.clear();
    scenario_text.clear();
    world_path.clear();
    world_text.clear();
    tree_text.clear();
    grafcet_text.clear();
    history.clear();
    ui.realtime_factor = 0.0F;
    ui.manual_faults.clear();
    ui.fault_pick.clear();
    ui.timeline_memory = {};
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
    owns_clock = false;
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
    plugins.stop();
    plugins.detach();
    external_session.reset();
    simulation.reset();
    logic.reset();
    plugins.release();
    scene_view.reset();
    scene.reset();
    world = std::make_unique<compages::world::World>();
    scene = std::make_unique<compages::renderer::Scene>(*world);
    auto const clear = viewClearColor();
    scene->background(clear.x, clear.y, clear.z).ambient(0.35F, 0.35F, 0.38F);
    // A sun about 40 degrees high, from the side: the shadows stretch on
    // the floor and show where each object stands.
    scene->sun("Sun").rotation(robotik::Radians(-0.75F),
                               compages::Vector3f(1.0F, 0.0F, 0.6F));
    view_camera = scene->camera("ViewCamera");
    scene->activeCamera(view_camera);
    scene_view = std::make_unique<SimulatorView>(*scene);
    try
    {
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
            error = "this graphics demo has no viewer";
            return;
        }
        // Prepared first: a package opened by its path brings its own asset
        // pack, which the world may use.
        robotik::PluginPrepare const prepared = plugins.prepare(scenario_path);
        if (prepared != robotik::PluginPrepare::Ready)
        {
            error = plugins.error().empty() ? "scenario is not a demo package"
                                            : plugins.error();
            return;
        }
        // The files, with the language model chosen in the Model list of the Conversation panel.
        robotik::Result<robotik::ScenarioSource> source =
            robotik::loadScenarioSource(scenario_path);
        if (!source)
        {
            error = source.error();
            plugins.release();
            return;
        }
        source.value().llm = llm;
        robotik::Result<robotik::Scenario> loaded =
            robotik::readScenario(source.value(), plugins.assets());
        if (!loaded)
        {
            error = loaded.error();
            plugins.release();
            return;
        }
        robotik::Scenario scenario = loaded.take();
        world_path = source.value().world_file;
        world_text = readText(world_path);
        tree_text = readText(scenario.mission.controller.behavior_tree);
        if (scenario.mission.controller.grafcet)
        {
            grafcet_text = readText(scenario.mission.controller.grafcet->file);
        }
        if (tool_override)
        {
            if (robotik::Result<void> mounted = robotik::mountTool(
                    scenario.cell, tool_override_name, tool_override_robot);
                !mounted)
            {
                error = mounted.error();
                plugins.release();
                return;
            }
        }
        owns_clock = plugins.ownsClock();
        scenario_title = plugins.scenarioName();
        simulation = std::make_unique<robotik::Simulation>(
            *world, std::move(scenario), scene_view.get(), plugins.logic());
        plugins.attach(simulation.get());
        if (plugins.start() != ROBOTIK_PLUGIN_OK)
        {
            error = plugins.error().empty() ? "plugin start failed"
                                            : plugins.error();
            plugins.detach();
            simulation.reset();
            plugins.release();
            return;
        }
    }
    catch (std::exception const& failure)
    {
        error = failure.what();
        plugins.detach();
        simulation.reset();
        plugins.release();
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
        ui.selection = { SelectionKind::Robot, ui.robot };
    seed = simulation->seed().value;
    ui.plotted.assign(shownRobot(*this).getJoints().countJoints(), false);
    if (!ui.plotted.empty())
        ui.plotted.front() = true;
    ui.place_plugin_panels = true;
    ui.focus_plugin_panel = true;
    history.record(shownRobot(*this), simulation->time());
    connectExternal();

    // Compages uses Y pointing up. After converting the robot model, the robot
    // stands on the XZ plane. View the table from above and in front. A package
    // can replace this camera setting.
    robotik::PluginPackage const* package =
        plugins.catalog().matchScenario(scenario_path).package;
    bool const has_view = package != nullptr && package->has_view;
    if (!scene_view->hasGround() && (!has_view || package->floor))
    {
        // A grid on the floor: distances and heights read at a glance.
        static std::filesystem::path const grid = floorGrid();
        compages::world::Entity floor =
            scene->plane("Floor", compages::renderer::texture(grid.string()));
        // In the world, not on the robot: a floating base would carry it.
        floor.parent(simulation->cell().worldFrame())
            .position(0.0F, 0.0F, -0.001F)
            .scale(3.0F);
        noShadow(floor);
    }
    if (has_view)
    {
        view_camera.position(package->eye[0], package->eye[1], package->eye[2])
            .add<compages::world::Rig>(compages::Vector3f(
                package->target[0], package->target[1], package->target[2]));
        tuneViewRig(*world,
                    view_camera,
                    { package->distance[0], package->distance[1] });
        auto& lens = view_camera.get<compages::world::Camera>();
        lens.near_plane = package->clip[0];
        lens.far_plane = package->clip[1];
        if (package->has_background)
        {
            // The Scene clears its view with its background.
            scene->background(package->background[0],
                              package->background[1],
                              package->background[2]);
        }
    }
    else
    {
        view_camera.position(1.6F, 1.2F, 1.6F)
            .add<compages::world::Rig>(compages::Vector3f(0.35F, 0.15F, 0.0F));
        tuneViewRig(*world, view_camera, { 0.15F, 20.0F });
    }
    if (auto prepared = scene->prepare(); !prepared)
    {
        error = prepared.error();
    }
    m_lag = robotik::Seconds(0.0);
    m_reported = false;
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
    ui.manual_faults.clear();
    ui.timeline_memory = {};
    simulation->reset(robotik::Seed{ p_seed });
    // Replay (or a new seed) means: run it again, even from a pause.
    playing = true;
    history.clear();
    history.record(shownRobot(*this), simulation->time());
    m_lag = robotik::Seconds(0.0);
    m_reported = false;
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

// -----------------------------------------------------------------------------
void App::stepExternal()
{
#ifdef ROBOTIK_HAS_HOST
    for (std::string const& line : external_server->receive())
    {
        client_left = false;
        // The scenario is the single run of the session.
        robotik::Result<robotik::ConfigNode> const parsed =
            robotik::ConfigNode::parse(line);
        bool const request = parsed && parsed.value().isMap() &&
                             parsed.value().text("jsonrpc") == "2.0";
        std::string const method =
            request ? parsed.value().text("method") : std::string();
        if (method == "runs" || method == "next")
        {
            robotik::ConfigNode const& params = parsed.value().at("params");
            std::string result;
            if (method == "runs")
            {
                result = "{\"runs\": [" +
                         robotik::describeRun(*simulation, "default", 0U, 1U) +
                         "]}";
            }
            else if (params.isMap() && params.has("index"))
            {
                robotik::Result<std::uint32_t> const index =
                    params.count("index", 0U);
                if (index && index.value() == 0U)
                {
                    result =
                        robotik::announceRun(*simulation, "default", 0U, 1U);
                }
                run_announced = true;
            }
            else
            {
                result =
                    run_announced
                        ? std::string("{\"run\": null}")
                        : robotik::announceRun(*simulation, "default", 0U, 1U);
                run_announced = true;
            }
            // A request without id is a notification: no answer.
            if (parsed.value().has("id"))
            {
                std::string const id = robotik::jsonRpcId(parsed.value());
                external_server->send(
                    result.empty()
                        ? robotik::jsonRpcError(
                              id,
                              robotik::ExternalSession::INVALID_PARAMS,
                              "no run of this index: there is 1 run")
                        : robotik::jsonRpcResult(id, result));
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
        // The next client starts with a reset, on a new session.
        openExternalSession();
    }
    // A reset of the other simulator starts a new run, reported in turn.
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
void App::step(robotik::Seconds p_elapsed)
{
    if (external_session)
    {
        stepExternal();
        return;
    }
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
            plugins.afterStep(
                robotik::allowedTime(pace(), robotik::Seconds(p_elapsed)));
        }
        seed = simulation->seed().value;
        return;
    }
    if (simulation->finished() && !m_reported)
    {
        m_reported = true;
        report(*simulation);
        // The run is over: freeze the scene on its last state. Manual mode
        // (Joints, Teach Pendant) still moves the robot.
        playing = false;
    }
    if (step_once)
    {
        step_once = false;
        if (teach.manual)
        {
            teach.player.update(shownRobot(*this),
                                robotik::Seconds(SIMULATOR_DT_S));
        }
        simulation->step(robotik::Seconds(SIMULATOR_DT_S));
        plugins.afterStep(robotik::Seconds(SIMULATOR_DT_S));
        return;
    }
    // In Manual mode the mission is suspended and the robot is live: the
    // operator moves it without pressing Play.
    if (!playing && !teach.manual)
    {
        plugins.setPaused(true);
        m_lag = robotik::Seconds(0.0);
        return;
    }
    plugins.setPaused(false);
    // Manual mode runs at the wall speed, whatever the speed of the run.
    robotik::Pacer const manual{ robotik::Pacer::Mode::RealTime, 1.0 };
    // A real language model thinks: its delay is wall time, so the run
    // follows the wall clock at x1 meanwhile, whatever the speed chosen.
    robotik::MissionDialog const* const dialog =
        simulation->mission().findDialog();
    // The robot loads its language model before its job: the clock starts
    // when the model is ready (LlmSpec::warm_up).
    if (dialog != nullptr && !dialog->isReady())
    {
        m_lag = robotik::Seconds(0.0);
        return;
    }
    bool const wall_time =
        playing && dialog != nullptr && dialog->isThinkingInWallTime();
    m_lag += wall_time ? robotik::Seconds(p_elapsed)
                       : robotik::allowedTime(playing ? pace() : manual,
                                              robotik::Seconds(p_elapsed));
    int steps = 0;
    while (m_lag >= robotik::Seconds(SIMULATOR_DT_S) &&
           steps < SIMULATOR_MAX_STEPS_PER_FRAME)
    {
        if (teach.manual)
        {
            teach.player.update(shownRobot(*this),
                                robotik::Seconds(SIMULATOR_DT_S));
        }
        simulation->step(robotik::Seconds(SIMULATOR_DT_S));
        plugins.afterStep(robotik::Seconds(SIMULATOR_DT_S));
        history.record(shownRobot(*this), simulation->time());
        m_lag -= robotik::Seconds(SIMULATOR_DT_S);
        ++steps;
    }
    if (steps == SIMULATOR_MAX_STEPS_PER_FRAME)
    {
        m_lag = robotik::Seconds(0.0);
    }
}
