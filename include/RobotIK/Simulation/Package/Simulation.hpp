// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Simulation.hpp
//! Runs a scenario, checks its conditions after each update, and records the
//! result.
//!
//! A scenario combines a world description, a mission and result checks. @ref
//! robotik::CellDesc describes what exists; @ref robotik::SimulatedMissionSpec describes
//! the job. The scenario adds a time limit, a stop condition and assertions.
//! Simulation builds the @ref robotik::SimulatedMission, advances it and checks the
//! assertions after each step. A 3D view attaches to the feed of its cell
//! (@ref robotik::SimulatedCell::feed) when a program wants to watch.
//!
//! When: to run a scenario file and get a verdict (the hosts, the tests, an
//! experiment). To run a mission on real robots, use @ref robotik::Mission
//! on a @ref robotik::RoboticCell instead: it has no assertions and no truth
//! (doc/guides/run-a-mission-without-the-simulator.md).
//!
//! @par Contract
//! - Promises: the verdicts are frozen when the run ends; @c ended is emitted
//!   once; @c assertionChanged when an assertion changes color.
//! - Expects: a scenario read by @ref robotik::loadScenario.
//! - Errors: a scenario whose cell cannot be built throws
//!   @c std::runtime_error in the constructor.
//! - Limits: one scenario per object; an experiment makes one Simulation per
//!   run, and a factory one per cell.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include <memory>
#include <functional>
#include <filesystem>

#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! One run of a scenario, replayable from a seed.
//!
//! A @ref SimulatedMission runs robots, but it does not know when a run is over nor if
//! it passed: that belongs to the scenario file. The simulation adds this
//! judgement around a cell. It compiles the assertions and the @c stop_when
//! condition once, measures the metrics once per step, and gives each
//! assertion its verdict. Use it when a run must answer "pass or fail": the
//! hosts, an experiment, a test of a scenario file. A program that only
//! drives robots uses the cell alone.
//!
//! The run ends when the controller finishes, the @c stop_when condition
//! holds, the @c timeout elapses or an assertion marked @c stop fails. The
//! physics keeps running afterwards; the verdicts are frozen. @ref ended,
//! @ref assertionChanged and the signals of the cell tell an interface what
//! changed. Pass or fail is never decided in C++: a scenario logic publishes
//! metrics, the assertions of the file judge them.
//!
//! From tests/Examples/TestLayerExamples.cpp (PackageScenarioFile):
//! @code
//! auto scenario = robotik::loadScenario("hello.scenario.yaml", assets);
//! HelloLogic logic;
//! compages::world::World world;
//! robotik::Simulation simulation(world, scenario.take(), nullptr, &logic);
//! while (!simulation.finished())
//!     simulation.step(robotik::Seconds(0.01));
//! bool const ok = simulation.passed();
//! @endcode
// ****************************************************************************
class Simulation: private compages::NotCopiable
{
    // Keep the module loaded through destruction of every callback and signal.
    std::unique_ptr<compages::world::World> m_owned_world;
    std::unique_ptr<PluginSession> m_plugin;
    bool m_dispatching_plugin = false;

public:

    // ************************************************************************
    //! How @ref openPlugin finds the plugin and reads the scenario. Every
    //! field has a default: the standard plugin folders, the scenario file
    //! as it is.
    // ************************************************************************
    struct PluginSetup
    {
        //! One more package, or folder of packages, to search before the
        //! standard ones (@c ROBOTIK_PLUGINS, @c lib/robotik/plugins);
        //! empty for none.
        std::filesystem::path plugins{};
        //! Reads the scenario with the asset packs of the plugin package (an
        //! experiment case applies its overrides here); empty reads the
        //! scenario file as it is.
        std::function<Result<Scenario>(AssetResolver const&)> scenario{};
    };

    // -------------------------------------------------------------------------
    //! Builds the simulation of a scenario and its world, headless.
    //! @param p_scenario Scenario to run (read from a file, or built in C++).
    //! @param p_logic Scenario logic (skills, detectors, metrics), or null;
    //!   not owned: it must outlive the simulation.
    //! @return The simulation, reset with the scenario seed, or why it could
    //!   not be built.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    open(Scenario p_scenario, ScenarioLogic* p_logic = nullptr);

    // -------------------------------------------------------------------------
    //! Same, from a scenario file; its models are found with
    //! @ref AssetResolver::standard.
    //! @param p_file Scenario file (@c x.scenario.yaml).
    //! @param p_logic Scenario logic, or null; not owned.
    //! @return The simulation, or why the file or the world is wrong.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    open(std::filesystem::path const& p_file, ScenarioLogic* p_logic = nullptr);

    // -------------------------------------------------------------------------
    //! Builds the simulation of a scenario of a plugin package: finds the
    //! package of @p_file, loads its library, creates its scenario logic,
    //! builds the simulation and starts the plugin. The library is owned:
    //! it is closed with the simulation.
    //! @param p_file Scenario file of a plugin package.
    //! @param p_setup Where else to search, how to read the scenario.
    //! @return The running simulation, or why the plugin, the file or the
    //!   world is wrong (a file outside a package, a missing dependency, a
    //!   plugin that refuses).
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    openPlugin(std::filesystem::path const& p_file, PluginSetup p_setup);

    //! @copydoc openPlugin(std::filesystem::path const&, PluginSetup)
    //! With the default @ref PluginSetup.
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    openPlugin(std::filesystem::path const& p_file);

    ~Simulation();

    //! Run to a verdict or an absolute time limit, including plugin updates.
    //! Return false if the period is invalid or the run did not pass.
    bool run(Seconds p_limit, Seconds p_dt = Seconds(0.01));

    //! Only openPlugin() owns a plugin session.
    [[nodiscard]] PluginSession* plugin() { return m_plugin.get(); }
    [[nodiscard]] SceneFeed& feed() { return cell().feed(); }
    [[nodiscard]] compages::world::World& world() { return cell().world(); }

    //! Why a run ended.
    enum class Outcome : std::uint8_t
    {
        Running,             //!< Not ended.
        ControllerSucceeded, //!< The tree, the planner or the scenario logic succeeded.
        ControllerFailed, //!< The tree, the planner or the scenario logic failed.
        StopCondition,    //!< The @c stop_when condition holds.
        //! The person of @c dialog.user said everything and the robot is done.
        DialogDone,
        Timeout,          //!< The @c timeout elapsed.
        AssertionFailed, //!< An assertion marked @c stop failed.
        //! The host ended the run (@ref conclude).
        Interrupted,
    };

    Simulation(Simulation&&) = delete;
    Simulation& operator=(Simulation&&) = delete;

    // -------------------------------------------------------------------------
    //! Builds the cell of the scenario, then resets with the scenario seed.
    //! @param p_world ECS world receiving the entities.
    //! @param p_scenario Scenario to run.
    //! @param p_logic Task plugin (skills, detectors, metrics); not owned.
    //! @throws std::runtime_error when the cell cannot be built, or when a
    //!   condition of the assertions or of @c stop_when does not compile
    //!   (an unknown metric, query or entity: see Condition.hpp).
    // -------------------------------------------------------------------------
    Simulation(compages::world::World& p_world,
               Scenario p_scenario,
               ScenarioLogic* p_logic = nullptr);

    // -------------------------------------------------------------------------
    //! Starts a new episode: same seed, same episode.
    //! @param p_seed Seed of the episode (see @ref SimulatedMission::reset).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    //! New episode with the scenario seed.
    void reset()
    {
        reset(Seed{ m_scenario.mission.seed });
    }

    // -------------------------------------------------------------------------
    //! Steps the cell, then checks the assertions and the end of the run.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

    //! @return The mission being run: controller, skills, beliefs.
    [[nodiscard]] SimulatedMission& mission()
    {
        return m_mission;
    }

    //! @copydoc mission()
    [[nodiscard]] SimulatedMission const& mission() const
    {
        return m_mission;
    }

    //! @return The cell of the mission: robots, objects, physics, truth.
    [[nodiscard]] SimulatedCell& cell()
    {
        return m_mission.cell();
    }

    //! @copydoc cell()
    [[nodiscard]] SimulatedCell const& cell() const
    {
        return m_mission.cell();
    }

    //! @return The scenario being run.
    [[nodiscard]] Scenario const& scenario() const
    {
        return m_scenario;
    }

    //! @return Simulated time since the reset.
    [[nodiscard]] Seconds time() const
    {
        return m_mission.cell().time();
    }

    //! @return Seed of the current episode.
    [[nodiscard]] Seed seed() const
    {
        return m_mission.seed();
    }

    // --- End of run -----------------------------------------------------------

    //! @return Why the run ended, or @c Running.
    [[nodiscard]] Outcome outcome() const
    {
        return m_outcome;
    }

    //! @return True once the run ended (the physics may keep running).
    [[nodiscard]] bool finished() const
    {
        return m_outcome != Outcome::Running;
    }

    // -------------------------------------------------------------------------
    //! Ends the run now (the host's own limit): pending assertions get their
    //! final verdict. No effect on a finished run.
    // -------------------------------------------------------------------------
    void conclude();

    //! @return Assertions with their verdicts (live while running).
    [[nodiscard]] std::vector<Check> const& checks() const
    {
        return m_assertions.checks();
    }

    //! @return True when the run finished and every assertion passed.
    [[nodiscard]] bool passed() const
    {
        return m_assertions.passed();
    }

    // --- Events ---------------------------------------------------------------

    //! Emitted when an assertion turns green or red (see @ref ok), with its
    //! index in @ref checks and its new color. Every assertion is emitted at
    //! the first step of an episode.
    Signal<std::size_t, bool> assertionChanged;

    //! Emitted once when the run ends, with the reason.
    Signal<Outcome> ended;

    // -------------------------------------------------------------------------
    //! Evaluates a condition on the metrics and the truth of the cell (a
    //! one-off question: the assertions are compiled once).
    //! @param p_condition E.g. @c "(inside red_cube box)".
    //! @return What was measured and whether it holds; @c known false and
    //!   the reason when the condition does not compile.
    // -------------------------------------------------------------------------
    [[nodiscard]] Evaluation evaluate(std::string_view p_condition) const;

private:

    //! Updates the assertions and ends the run when a stop rule holds.
    void settle();
    //! Ends the run: final verdicts, frozen outcome, controller stopped.
    void finish(Outcome p_outcome);
    //! Emits @ref assertionChanged for the assertions whose color changed.
    void announceChecks();

    //! The scenario being run.
    Scenario m_scenario;
    //! The mission built from it.
    SimulatedMission m_mission;
    //! Judges the assertions.
    AssertionEngine m_assertions;
    //! The conditions of @ref m_assertions, compiled once.
    std::vector<Condition> m_conditions;
    //! The @c stop_when condition, compiled once; empty when none.
    Condition m_stop_when;
    //! Metrics of the last step, kept to reuse their strings.
    Metrics m_metrics;
    //! Why the run ended.
    Outcome m_outcome = Outcome::Running;
    //! Last color announced of each assertion: 0 red, 1 green, 2 unknown.
    std::vector<std::uint8_t> m_colors;
};

// ----------------------------------------------------------------------------
//! @param p_outcome Outcome to name.
//! @return For example "timeout" or "controller succeeded".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(Simulation::Outcome p_outcome);

} // namespace robotik
