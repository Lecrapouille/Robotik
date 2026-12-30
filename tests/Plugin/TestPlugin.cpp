// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>

#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "simulation/Package/Plugin/PluginManager.hpp"

#include "Compages/World/World.hpp"

#include <cstdlib>
#include <string>

// -----------------------------------------------------------------------------
//! Resolves a path from the repository root, from build/ or from src.
static std::filesystem::path repo(std::filesystem::path const& p_relative)
{
    for (char const* root : { ".", ".." })
    {
        std::filesystem::path const candidate =
            std::filesystem::path(root) / p_relative;
        if (std::filesystem::exists(candidate))
        {
            return candidate;
        }
    }
    return p_relative;
}

// -----------------------------------------------------------------------------
//! Directory of the build, next to the sources or one level above.
static std::filesystem::path buildRoot()
{
    for (char const* root : { "build", "../build" })
    {
        if (std::filesystem::is_directory(root))
        {
            return root;
        }
    }
    return "build";
}

// -----------------------------------------------------------------------------
//! Directory of the built plugins: next to the test program
//! (<build>/bin/RobotIK-tests, <build>/lib/robotik/plugins).
static std::filesystem::path pluginsRoot()
{
    std::error_code error;
    std::filesystem::path const program =
        std::filesystem::read_symlink("/proc/self/exe", error);
    return error ? buildRoot() / "plugins"
                 : program.parent_path().parent_path() / "lib" / "robotik" /
                       "plugins";
}

// -----------------------------------------------------------------------------
//! Draws the first plugin panel and returns the text it wrote.
static std::string drawPanel(robotik::PluginHost const& p_host)
{
    if (p_host.panels().empty() || p_host.panels().front().draw == nullptr)
    {
        return {};
    }
    std::string text;
    RobotIKCanvas canvas{};
    canvas.size = static_cast<std::uint32_t>(sizeof(canvas));
    canvas.impl = &text;
    canvas.text = [](RobotIKCanvas const* p_canvas, char const* p_line)
    {
        auto* buffer = static_cast<std::string*>(p_canvas->impl);
        if (p_line != nullptr)
        {
            buffer->append(p_line);
        }
    };
    p_host.panels().front().draw(p_host.panels().front().user, &canvas);
    return text;
}

// -----------------------------------------------------------------------------
TEST(PluginCatalog, ReadsTheLibrariesAndTheirLicense)
{
    robotik::PluginCatalog catalog;
    std::vector<std::filesystem::path> const roots{
        repo("demos/LineFollower"), repo("demos/HumanoidWalk")
    };
    catalog.scan(roots);
    robotik::PluginPackage const* follower =
        catalog.findPackage("robotik.line_follower");
    ASSERT_NE(follower, nullptr);
    ASSERT_EQ(follower->system.size(), 1U);
    EXPECT_EQ(follower->system[0].name, "opencv4");
    EXPECT_EQ(follower->system[0].license, "Apache-2.0");
    ASSERT_EQ(follower->thirdparties.size(), 1U);
    EXPECT_EQ(follower->thirdparties[0].name, "AprilRobotics/apriltag");
    EXPECT_EQ(follower->thirdparties[0].url,
              "https://github.com/AprilRobotics/apriltag");
    EXPECT_EQ(follower->thirdparties[0].license, "BSD-2-Clause");

    robotik::PluginPackage const* walk =
        catalog.findPackage("robotik.humanoid_walk");
    ASSERT_NE(walk, nullptr);
    ASSERT_GE(walk->thirdparties.size(), 3U);
    // A quoted value keeps its colon; an entry without repo keeps its url.
    EXPECT_EQ(walk->thirdparties[0].description,
              "LimX HU_D04 humanoid: URDF and meshes");
    EXPECT_EQ(walk->thirdparties[2].name, "onnxruntime");
    EXPECT_EQ(walk->thirdparties[2].url, "https://onnxruntime.ai");
    EXPECT_EQ(walk->thirdparties[2].license, "MIT");
    // The network of the camera scenarios: a model, credited like a library.
    ASSERT_EQ(walk->thirdparties.size(), 4U);
    EXPECT_EQ(walk->thirdparties[3].name, "YOLOX");
    EXPECT_EQ(walk->thirdparties[3].license, "Apache-2.0");
}

// -----------------------------------------------------------------------------
TEST(PluginCatalog, OnePluginListsSeveralScenarios)
{
    robotik::PluginCatalog catalog;
    std::vector<std::filesystem::path> const roots{ repo(
        "doc/tutorials/HelloWorld") };
    catalog.scan(roots);
    ASSERT_EQ(catalog.packages().size(), 1U);
    robotik::PluginPackage const& package = catalog.packages().front();
    EXPECT_EQ(package.id, "robotik.hello_world");
    ASSERT_EQ(package.scenarios.size(), 4U);
    EXPECT_EQ(package.scenarios[0].id, "hello");
    EXPECT_EQ(package.scenarios[1].id, "wave");
    EXPECT_EQ(package.scenarios[2].id, "reach");
    EXPECT_EQ(package.scenarios[3].id, "skills");
    EXPECT_EQ(package.library.filename(), "librobotik_hello_world.so");
    EXPECT_EQ(catalog.findScenario(package.scenarios[0].file), &package);
    EXPECT_EQ(catalog.findScenario(package.scenarios[3].file)->id, package.id);
}

// -----------------------------------------------------------------------------
TEST(PluginCatalog, RejectsPathsThatLeaveThePackage)
{
    robotik::PluginCatalog catalog;
    std::vector<std::filesystem::path> const roots{
        repo("tests/Plugin/fixtures/escape"),
        repo("tests/Plugin/fixtures/slash")
    };
    catalog.scan(roots);
    EXPECT_TRUE(catalog.packages().empty());
    EXPECT_GE(catalog.errors().size(), 2U);
}

// -----------------------------------------------------------------------------
TEST(Scenario, ModelIdResolvesThroughTheAssetPacks)
{
    robotik::Scenario const scenario =
        robotik::loadScenario(
            repo("doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml"),
            testAssets())
            .take();
    EXPECT_EQ(scenario.mission.id, "hello");
    EXPECT_EQ(robotik::onlyRobot(scenario.cell).model.filename(),
              "robot_6axis.urdf");
    EXPECT_TRUE(
        std::filesystem::exists(robotik::onlyRobot(scenario.cell).model));
}

// -----------------------------------------------------------------------------
TEST(PluginCatalog, ReadsTheResourcesAndHostSections)
{
    robotik::PluginCatalog catalog;
    std::vector<std::filesystem::path> const roots{
        repo("demos/Painter"), repo("demos/PickAndPlace")
    };
    catalog.scan(roots);
    ASSERT_EQ(catalog.packages().size(), 2U)
        << (catalog.errors().empty() ? "" : catalog.errors().front());
    robotik::PluginPackage const* painter =
        catalog.findPackage("robotik.painter");
    ASSERT_NE(painter, nullptr);
    EXPECT_EQ(painter->api_version, ROBOTIK_PLUGIN_ABI_VERSION);
    EXPECT_EQ(robotik::toString(painter->version), "1.0.0");
    EXPECT_EQ(painter->resources.filename(), "data");
    ASSERT_EQ(painter->packs.size(), 2U);
    EXPECT_EQ(painter->packs[0].id, "robotik.robots.generic.arm6");
    EXPECT_EQ(robotik::toString(painter->packs[0].version), "1.0.0");
    EXPECT_FALSE(painter->owns_clock);
    robotik::PluginPackage const* pick =
        catalog.findPackage("robotik.pick_and_place");
    ASSERT_NE(pick, nullptr);
    EXPECT_FALSE(pick->owns_clock);
    // The clock and the submenu are chosen per scenario.
    ASSERT_FALSE(pick->scenarios.empty());
    EXPECT_FALSE(pick->scenarios.front().owns_clock);
    EXPECT_EQ(pick->scenarios.front().menu, "Behavior tree");
    auto const rl =
        std::ranges::find_if(pick->scenarios,
                             [](robotik::PluginScenario const& p_scenario)
                             { return p_scenario.id == "pick_and_place_rl"; });
    ASSERT_NE(rl, pick->scenarios.end());
    EXPECT_TRUE(rl->owns_clock);
    EXPECT_EQ(rl->menu, "Reinforcement learning");
}

// -----------------------------------------------------------------------------
TEST(PluginCatalog, RejectsAnotherPluginApi)
{
    robotik::PluginCatalog catalog;
    std::vector<std::filesystem::path> const roots{ repo(
        "tests/Plugin/fixtures/api") };
    catalog.scan(roots);
    EXPECT_TRUE(catalog.packages().empty());
    ASSERT_EQ(catalog.errors().size(), 1U);
    EXPECT_NE(catalog.errors().front().find("plugin API 99"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(PluginSession, RefusesAPackageWhosePackIsMissing)
{
    robotik::PluginSession session;
    session.scan(repo("tests/Plugin/fixtures/nopack"));
    std::filesystem::path const scenario =
        repo("tests/Plugin/fixtures/nopack/scenarios/one.scenario.yaml");
    robotik::Result<void> const refused = session.prepare(scenario);
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("robotik.unknown"), std::string::npos)
        << refused.error();
}

// -----------------------------------------------------------------------------
TEST(PluginSession, APackageOfScenariosOnlyRunsWithoutALibrary)
{
    std::filesystem::path const scenario =
        repo("tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml");
    robotik::PluginSession session;
    session.setHeadless(true);
    robotik::Result<void> const ready = session.prepare(scenario);
    ASSERT_TRUE(ready) << ready.error();
    EXPECT_EQ(session.logic(), nullptr);

    auto opened = robotik::Simulation::openPlugin(scenario);
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();
    auto owner = opened.take();
    EXPECT_EQ(owner.get(), &simulation);
    EXPECT_FALSE(owner->run(robotik::Seconds(1.0), robotik::Seconds(0.0)));
    EXPECT_TRUE(owner->run(robotik::Seconds(60.0), robotik::Seconds(0.05)));
    EXPECT_TRUE(simulation.passed());
    EXPECT_EQ(simulation.outcome(), robotik::Simulation::Outcome::StopCondition);
}

// -----------------------------------------------------------------------------
TEST(PluginManager, MissingLibraryAndIncompatibleAbi)
{
    std::filesystem::path const directory = buildRoot() / "plugins-fixtures";
    std::filesystem::create_directories(directory);
    std::filesystem::path const empty = directory / "empty.so";
    std::filesystem::path const bad = directory / "bad_abi.so";
    std::string const compile_empty = "gcc -shared -fPIC -o " + empty.string() +
                                      " " +
                                      repo("tests/Plugin/empty.c").string();
    std::string const compile_bad =
        "gcc -shared -fPIC -I" + repo("include").string() + " -o " +
        bad.string() + " " + repo("tests/Plugin/bad_abi.c").string();
    ASSERT_EQ(std::system(compile_empty.c_str()), 0);
    ASSERT_EQ(std::system(compile_bad.c_str()), 0);

    robotik::PluginManager missing;
    EXPECT_EQ(missing.load((directory / "absent.so").string()),
              ROBOTIK_PLUGIN_ERR_NOT_FOUND);
    EXPECT_FALSE(missing.error().empty());

    robotik::PluginManager symbols;
    EXPECT_EQ(symbols.load(empty.string()), ROBOTIK_PLUGIN_ERR_NOT_FOUND);
    EXPECT_FALSE(symbols.error().empty());

    robotik::PluginManager abi;
    EXPECT_EQ(abi.load(bad.string()), ROBOTIK_PLUGIN_ERR_ABI);
    EXPECT_EQ(abi.state(), robotik::PluginState::Unloaded);
}

// -----------------------------------------------------------------------------
TEST(PluginSession, LifecycleKeepsTheLibraryAcrossScenarios)
{
    std::filesystem::path const package = pluginsRoot() / "HelloWorld";
    std::filesystem::path const library = package / "librobotik_hello_world.so";
    if (!std::filesystem::is_regular_file(library))
    {
        GTEST_SKIP() << "hello world plugin is not built";
    }
    robotik::PluginSession session;
    session.scan(package);
    std::filesystem::path const hello =
        package / "scenarios" / "hello.scenario.yaml";
    std::filesystem::path const wave =
        package / "scenarios" / "wave.scenario.yaml";
    robotik::require(session.prepare(hello));
    compages::world::World world;
    {
        // The simulation starts the plugin, updates it and stops it.
        robotik::Simulation simulation(
            world,
            robotik::require(robotik::loadScenario(hello, session.assets())),
            session.logic());
        robotik::require(simulation.plug(session));
        // 'H' is a key press and a home request.
        robotik::require(session.publishKey('H'));
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_NE(drawPanel(session.host()).find("scenario hello"),
              std::string::npos);
    EXPECT_NE(drawPanel(session.host()).find("updates=1 keys=1 homes=1"),
              std::string::npos);
    ASSERT_FALSE(session.host().menus().empty());
    session.host().menus().front().callback(
        session.host().menus().front().user);
    EXPECT_NE(drawPanel(session.host()).find("homes=2"), std::string::npos);

    robotik::require(session.prepare(wave));
    EXPECT_EQ(session.scenarioName(), "2. Move a joint");
    EXPECT_EQ(drawPanel(session.host()).find("hello"), std::string::npos);
    session.host().menus().front().callback(
        session.host().menus().front().user);

    // Setup failure is requested through the manager after a normal load.
    robotik::PluginManager manager;
    ASSERT_EQ(manager.load(library.string()), ROBOTIK_PLUGIN_OK);
    robotik::PluginHost host;
    ASSERT_EQ(manager.create(host.api()), ROBOTIK_PLUGIN_OK);
    EXPECT_EQ(manager.setup("broken"), ROBOTIK_PLUGIN_ERR_SETUP);
    EXPECT_EQ(host.takeError(),
              "unknown scenario 'broken' (this plugin runs: "
              "hello, wave, reach, skills)");
    EXPECT_TRUE(host.takeError().empty()) << "told once";
    EXPECT_TRUE(host.menus().empty());
    manager.shutdown();
    manager.destroy();
    EXPECT_EQ(manager.state(), robotik::PluginState::Loaded);
    EXPECT_EQ(manager.unload(), ROBOTIK_PLUGIN_OK);
    EXPECT_EQ(manager.state(), robotik::PluginState::Unloaded);
}

// -----------------------------------------------------------------------------
TEST(OpenSimulation,
     InverseKinematicsAssertionTurnsGreenWithoutStoppingEarly)
{
    std::filesystem::path const scenario =
        pluginsRoot() / "HelloWorld" / "scenarios" / "reach.scenario.yaml";
    if (!std::filesystem::is_regular_file(pluginsRoot() / "HelloWorld" /
                                          "librobotik_hello_world.so"))
    {
        GTEST_SKIP() << "hello world plugin is not built";
    }
    // The library, its scenario logic and the world belong to the
    // simulation: one call, closed in the right order at the end.
    auto opened = robotik::Simulation::openPlugin(
        scenario, { .plugins = pluginsRoot() });
    ASSERT_TRUE(opened) << opened.error();
    ASSERT_NE(opened.value()->plugin(), nullptr);
    robotik::Simulation& simulation = *opened.value();

    bool saw_failure = false;
    EXPECT_FALSE(simulation.finished());
    for (auto const& check : simulation.checks())
    {
        if (check.text.find("reach.error") != std::string::npos && !ok(check))
        {
            saw_failure = true;
        }
    }
    EXPECT_TRUE(saw_failure);

    for (int step = 0; step < 800 && !simulation.finished(); ++step)
    {
        opened.value()->step(robotik::Seconds(0.01)); // the plugin is called too
    }
    EXPECT_TRUE(simulation.finished());
    bool recovered = false;
    for (auto const& check : simulation.checks())
    {
        if (check.text.find("reach.error") != std::string::npos)
        {
            recovered = check.verdict == robotik::Check::Verdict::Passed;
        }
    }
    EXPECT_TRUE(recovered);
}

// -----------------------------------------------------------------------------
//! Runs a scenario of the DualArm plugin to its end; false when not built.
//! With @p p_parallel false the plan runs step by step: its assertions
//! (time, overlap) are written for the parallel plan, so only the success of
//! the controller is checked.
static bool runDualArm(std::string const& p_scenario,
                       double& p_time,
                       double& p_overlap,
                       bool p_parallel = true)
{
    std::filesystem::path const scenario = pluginsRoot() / "DualArm" /
                                           "scenarios" /
                                           (p_scenario + ".scenario.yaml");
    if (!std::filesystem::is_regular_file(pluginsRoot() / "DualArm" /
                                          "librobotik_dual_arm.so"))
    {
        return false;
    }
    // The plan runs its independent steps together unless told otherwise:
    // the override is applied with the asset packs of the plugin package.
    robotik::Simulation::PluginSetup setup;
    setup.plugins = pluginsRoot();
    setup.scenario = [&](robotik::AssetResolver const& p_assets)
    {
        robotik::ScenarioSource source =
            robotik::loadScenarioSource(scenario).take();
        if (!p_parallel)
        {
            EXPECT_TRUE(
                robotik::overrideValue(source,
                                       "scenario.controller.planner.parallel",
                                       robotik::ConfigNode("false")));
        }
        return robotik::readScenario(source, p_assets);
    };
    auto opened =
        robotik::Simulation::openPlugin(scenario, std::move(setup));
    EXPECT_TRUE(opened) << opened.error();
    if (!opened)
    {
        return false;
    }
    robotik::Simulation& simulation = *opened.value();
    for (int step = 0; step < 6000 && !simulation.finished(); ++step)
    {
        opened.value()->step(robotik::Seconds(0.01));
    }
    if (p_parallel)
    {
        EXPECT_TRUE(simulation.passed()) << p_scenario;
    }
    else
    {
        EXPECT_EQ(simulation.outcome(),
                  robotik::Simulation::Outcome::ControllerSucceeded)
            << p_scenario;
    }
    p_time = simulation.time().value();
    p_overlap =
        query(simulation, "dual_arm.overlap").value_or(-1.0);
    return true;
}

// -----------------------------------------------------------------------------
TEST(PluginSession, TwoArmsSortFasterWithAParallelPlan)
{
    double parallel = 0.0;
    double sequential = 0.0;
    double overlap = 0.0;
    double none = 0.0;
    if (!runDualArm("conveyor", parallel, overlap) ||
        !runDualArm("conveyor", sequential, none, false))
    {
        GTEST_SKIP() << "dual arm plugin is not built";
    }
    EXPECT_GT(overlap, 2.0);
    EXPECT_DOUBLE_EQ(none, 0.0);
    EXPECT_LT(parallel, 0.7 * sequential);
}

// -----------------------------------------------------------------------------
TEST(PluginSession, OneArmHoldsTheTrayFromBelowWhileTheOtherDrillsIt)
{
    double time = 0.0;
    double overlap = 0.0;
    if (!runDualArm("tray", time, overlap))
    {
        GTEST_SKIP() << "dual arm plugin is not built";
    }
    // The drilling ran during the carry (required concurrency).
    EXPECT_GT(overlap, 4.0);
}

// -----------------------------------------------------------------------------
TEST(PluginSession, TheRoomIsTidiedOneToyAtATime)
{
    std::filesystem::path const root = pluginsRoot() / "TidyRoom";
    if (!std::filesystem::is_regular_file(root / "librobotik_tidy_room.so"))
    {
        GTEST_SKIP() << "tidy room plugin is not built";
    }
    robotik::Simulation::PluginSetup setup;
    setup.plugins = pluginsRoot();
    auto opened = robotik::Simulation::openPlugin(
        root / "scenarios" / "tidy_room.scenario.yaml", std::move(setup));
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();
    for (int step = 0; step < 20000 && !simulation.finished(); ++step)
    {
        opened.value()->step(robotik::Seconds(0.01));
    }
    EXPECT_TRUE(simulation.passed());
    auto const attempts = simulation.mission().diagnostics().attempts;
    ASSERT_GE(attempts.size(), 7U);
    EXPECT_EQ(attempts[0].goal, "(tidy red_brick)") << "the nearest one";
    // The child took it out: the robot did it twice.
    EXPECT_EQ(std::ranges::count(attempts,
                                 std::string("(tidy red_brick)"),
                                 &robotik::Attempt::goal),
              2);
}

// ----------------------------------------------------------------------------
TEST(OpenSimulation, AScenarioOutsideAPackageIsAMessage)
{
    auto const opened = robotik::Simulation::openPlugin(
        repo("tests/Plugin/fixtures/no_package.scenario.yaml"));
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("not in a plugin package"), std::string::npos)
        << opened.error();
}
