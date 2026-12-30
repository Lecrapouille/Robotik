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
//! robotik::CellDesc describes what exists; @ref robotik::MissionSpec describes
//! the job. The scenario adds a time limit, a stop condition and assertions.
//! Simulation builds the @ref robotik::Mission, advances it and checks the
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

#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! One run of a scenario, replayable from a seed.
//!
//! A @ref Mission runs robots, but it does not know when a run is over nor if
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
//! robotik::Simulation simulation(world, scenario.take(), &logic);
//! while (!simulation.finished())
//!     simulation.step(robotik::Seconds(0.01));
//! bool const ok = simulation.passed();
//! @endcode
// ****************************************************************************
class Simulation final: private compages::NotCopiable
{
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

    //! Build one simulated robot from an asset name or model.
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    openRobot(std::string_view p_robot);

    //! Open a world with optional mission settings and portable setup.
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    openWorld(std::filesystem::path const& p_path,
              MissionSpec p_spec = {},
              std::function<void(Mission&)> p_setup = {});

    //! Open an in-memory world. The returned simulation owns its cell.
    [[nodiscard]] static Result<std::unique_ptr<Simulation>>
    openWorld(CellDesc p_desc,
              MissionSpec p_spec = {},
              std::function<void(Mission&)> p_setup = {});

    ~Simulation();

    //! Run to a verdict or an absolute time limit, including plugin updates.
    //! Return false if the period is invalid or the run did not pass.
    bool run(Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Runs a plugin with this simulation: starts it now, updates it at each
    //! @ref step, stops it when the simulation is destroyed. @ref openPlugin
    //! calls it; a host that shows the menus of the plugin keeps the session
    //! and calls it itself.
    //! @param p_session The prepared plugin whose logic this simulation got.
    //!   Not owned; destroy the simulation, then release the session.
    //! @return Why the plugin refused to start; it then stays unplugged.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> plug(PluginSession& p_session);

    //! @return The plugin that runs with this simulation, or null.
    [[nodiscard]] PluginSession* plugin()
    {
        return m_plugin;
    }

    //! @return What a view attaches to (the feed of the cell).
    [[nodiscard]] SceneFeed& feed()
    {
        return m_cell.feed();
    }

    //! @return The world of entities a view draws.
    [[nodiscard]] compages::world::World& world()
    {
        return m_cell.world();
    }

    //! Why a run ended.
    enum class Outcome : std::uint8_t
    {
        Running,             //!< Not ended.
        ControllerSucceeded, //!< The tree, the planner or the scenario logic succeeded.
        ControllerFailed, //!< The tree, the planner or the scenario logic failed.
        StopCondition,    //!< The @c stop_when condition holds.
        //! The person of @c dialog.user said everything and the robot is done.
        DialogDone,
        Timeout,         //!< The @c timeout elapsed.
        AssertionFailed, //!< An assertion marked @c stop failed.
        //! The host ended the run (@ref conclude).
        Interrupted,
        //! The plugin failed during the run (@ref error says why): the run
        //! never passes, whatever its assertions say.
        PluginFailed,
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
    //! @param p_seed Seed of the episode (see @ref Mission::reset).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    //! New episode with the scenario seed.
    void reset()
    {
        reset(Seed{ m_scenario.mission.seed });
    }

    // -------------------------------------------------------------------------
    //! Steps the cell, checks the assertions and the end of the run, then
    //! updates the plugin (@ref plug). A plugin that owns the clock (@c clock:
    //! @c plugin) makes the steps itself in its update: it then calls
    //! @ref step again for each period, and the cell alone moves.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

    //! Ensure every camera required by the scenario has a source.
    [[nodiscard]] Result<void> checkPictures() const;
    [[nodiscard]] Metrics metrics() const
    {
        Metrics result;
        measure(result);
        return result;
    }

    // -------------------------------------------------------------------------
    //! Copies the true prop positions into the @ref Beliefs, whatever
    //! their perception level. Used by the RL overlay (same observations as
    //! the headless environment). A mock of the perception: never call it
    //! from a skill.
    // -------------------------------------------------------------------------
    void observe();

    // --- The story and the faults --------------------------------------------

    // -------------------------------------------------------------------------
    //! Makes a person of the story say words now, as a @c say: of the story
    //! does: the microphones within range hear them at the next step. The
    //! simulator calls it when an operator types for a person.
    //! @param p_actor An actor of the world.
    //! @param p_text The words.
    //! @throws std::invalid_argument when @p_actor is not an actor of the
    //!   story.
    // -------------------------------------------------------------------------
    void sayAs(std::string_view p_actor, std::string p_text);

    // -------------------------------------------------------------------------
    //! Adds a keyword to the actions a story may use: a door that opens, a
    //! belt that jams. Call it in @ref ScenarioLogic::setup, as
    //! @ref SimulatedCell::addQuery; the story is built just after it, and
    //! refuses a keyword nobody added.
    //! @param p_action Keyword, options check and step.
    //! @throws std::invalid_argument when the keyword is built in
    //!   (@ref STORY_KEYWORDS) or added twice, or when @c play is null.
    //! @throws std::logic_error once the story is built (after setup).
    // -------------------------------------------------------------------------
    void addStoryAction(CustomStoryAction p_action);

    //! @return The faults of the scenario, to inject or clear by hand.
    [[nodiscard]] FaultInjector& faults()
    {
        return m_faults;
    }

    //! @return What the actors do (events, sentences said, log), read only;
    //!   null when the world has no actor and the scenario no story.
    [[nodiscard]] Story const* story() const
    {
        return m_story.get();
    }

    // -------------------------------------------------------------------------
    //! @return True when the person of @c dialog.user said every sentence
    //!   and the robot has nothing left to do for them (or asked a question
    //!   nobody will answer). False without @c user: lines.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isDialogDone() const;

    // --- Measures ------------------------------------------------------------

    // -------------------------------------------------------------------------
    //! Asks a query of the mission, of the story or of the cell (the truth)
    //! from C++, without writing text.
    //! @copydetails Mission::requireQuery
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double>
    requireQuery(std::string_view p_name,
                 std::vector<std::string> const& p_args) const;

    //! @return The metrics of the @ref Mission, the plugin metrics and those
    //!   of an external simulator, measured now.
    void measure(Metrics& p_metrics) const;

    //! @return The words of @ref Mission::vocabulary, the queries of the
    //!   cell, of the story and of an external simulator.
    [[nodiscard]] ConditionVocabulary vocabulary() const;

    // -------------------------------------------------------------------------
    //! Get a scenario trajectory ready for the chosen robot. Convert Cartesian
    //! target positions to coordinates relative to the robot base, using the
    //! world placement. Set its @c frame to the robot id. Joint trajectories
    //! stay unchanged. Pass the result to @ref TrajectoryPlayer or @ref
    //! toJoint, or read its positions with @ref toPoses.
    //! @param p_name Key under @c trajectories: in the scenario.
    //! @param p_robot Robot id; empty for the only robot of the cell.
    //! @return The trajectory.
    //! @throws std::invalid_argument for an unknown trajectory, robot or
    //!   frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Trajectory
    requireTrajectory(std::string_view p_name,
                      std::string_view p_robot = {}) const;

    // --- Getters -------------------------------------------------------------

    //! @return Values the scenario logic reads (section @c parameters: of
    //!   the scenario: gains, model choices...).
    [[nodiscard]] ConfigNode const& parameters() const
    {
        return m_scenario.parameters;
    }

    //! @return The mission being run: controller, skills, beliefs.
    [[nodiscard]] Mission& mission()
    {
        return m_mission;
    }

    //! @copydoc mission()
    [[nodiscard]] Mission const& mission() const
    {
        return m_mission;
    }

    //! @return The cell of the mission: robots, objects, physics, truth.
    [[nodiscard]] SimulatedCell& cell()
    {
        return m_cell;
    }

    //! @copydoc cell()
    [[nodiscard]] SimulatedCell const& cell() const
    {
        return m_cell;
    }

    //! @return The scenario being run.
    [[nodiscard]] Scenario const& scenario() const
    {
        return m_scenario;
    }

    //! @return Simulated time since the reset.
    [[nodiscard]] Seconds time() const
    {
        return m_cell.time();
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
        return m_outcome != Outcome::PluginFailed && m_assertions.passed();
    }

    //! @return Why the run could not go on (@c Outcome::PluginFailed); empty
    //!   otherwise.
    [[nodiscard]] std::string const& error() const
    {
        return m_error;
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

    //! Configures the logic and the drivers, before the first episode.
    void configure();
    //! Builds the story, once the logic declared its queries and resources.
    void buildStory();
    //! Puts the world, the beliefs, the story and the logic at the start.
    void resetWorld(Seed p_seed);
    //! One period of the world: decisions, physics, senses, story, logic, then
    //! the verdicts. No plugin here.
    void advance(Seconds p_dt);
    //! Plays the story for a period.
    void playStory(Seconds p_dt);
    //! Lets the logic act, move the world and measure.
    void runLogic(Seconds p_dt, Seconds p_measured);
    //! Update assertions and freeze the verdict when a stop rule holds.
    void settle();
    //! Ends the run: final verdicts, frozen outcome, controller stopped.
    void finish(Outcome p_outcome);
    //! Emits @ref assertionChanged for the assertions whose color changed.
    void announceChecks();

    // --- What the rest borrows: destroyed last -------------------------------

    //! World made by @ref open; null when the host lends its own.
    std::unique_ptr<compages::world::World> m_owned_world;
    //! Plugin made by @ref openPlugin: its library holds the code of every
    //! callback below.
    std::unique_ptr<PluginSession> m_owned_plugin;
    //! Logic made by @ref openWorld.
    std::unique_ptr<ScenarioLogic> m_owned_logic;
    //! The plugin that runs with this simulation (@ref plug), or null.
    PluginSession* m_plugin = nullptr;
    //! The plugin is in its update: a step it makes moves the cell alone.
    bool m_in_plugin = false;

    // --- The run -------------------------------------------------------------

    //! The scenario being run.
    Scenario m_scenario;
    //! The robots and the world. Before the mission, which borrows it and
    //! disconnects from it first.
    SimulatedCell m_cell;
    //! The job of the robots.
    Mission m_mission;
    //! The story action @c move_object: somebody moves an object. Only the
    //! truth changes; the robot learns it with its sensors.
    [[nodiscard]] CustomStoryAction moveObject();
    //! Writes the beliefs of the props at the truth or noisy_truth level.
    void perceiveTruth();
    //! Puts the sentences of the robot speakers in the story.
    void speak();
    //! Gives the microphones the sentences said in their range.
    void hear();
    //! Says the next sentence of @c dialog.user when its turn comes.
    void playUser();
    //! Gives a sentence of @c dialog.user to the robot that talks.
    void hearUser(Utterance const& p_sentence);
    //! @ref beliefFrame from the true base: turns the truth into beliefs
    //! (perception fidelity @c truth and @c noisy_truth).
    [[nodiscard]] Pose trueBeliefFrame() const;
    //! The queries only a simulation answers: belief errors, story.
    [[nodiscard]] std::vector<ConditionQuery> simulationQueries() const;

    //! Scenario logic, not owned, or null.
    ScenarioLogic* m_logic = nullptr;
    //! Faults of the scenario.
    FaultInjector m_faults;
    //! Where the beliefs about each prop come from, by id.
    std::map<std::string, PerceptionFidelity, std::less<>> m_perception_levels;
    //! The simulator feeds the beliefs of a prop or more.
    bool m_perception_mock = false;
    //! A prop or more is seen by the perception pipeline (gate its updates).
    bool m_any_sensed = true;
    //! Noise and misses of the noisy_truth level.
    Random m_perception_random;
    //! Queries only a simulation answers.
    std::vector<ConditionQuery> m_simulation_queries;
    //! Keywords the scenario logic added to the story; before the story,
    //! which keeps pointers on them.
    std::vector<CustomStoryAction> m_story_actions;
    //! What the actors do; null when the world has no actor and the
    //! scenario no story.
    std::unique_ptr<Story> m_story;
    //! Sentences of the story already given to the microphones.
    std::size_t m_heard = 0U;
    //! Sentences of @c dialog.user already said.
    std::size_t m_user_said = 0U;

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
    //! See @ref error.
    std::string m_error;
    //! Last color announced of each assertion: 0 red, 1 green, 2 unknown.
    std::vector<std::uint8_t> m_colors;
};

// ----------------------------------------------------------------------------
//! @param p_outcome Outcome to name.
//! @return For example "timeout" or "controller succeeded".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(Simulation::Outcome p_outcome);

// ----------------------------------------------------------------------------
//! @param p_simulation The running simulation.
//! @param p_id Entity id.
//! @return Where the beliefs about prop or actor @p p_id come from
//!   (sensed, truth, noisy_truth); @c Sensed for other entities.
// ----------------------------------------------------------------------------
[[nodiscard]] PerceptionFidelity perceptionOf(Simulation const& p_simulation,
                                              std::string_view p_id);

// ----------------------------------------------------------------------------
//! @param p_simulation The running simulation.
//! @return True when the simulator feeds the beliefs of a prop or more
//!   (see @ref PerceptionFidelity): written in the run report.
// ----------------------------------------------------------------------------
[[nodiscard]] bool hasPerceptionMock(Simulation const& p_simulation);

// ----------------------------------------------------------------------------
//! @param p_simulation The running simulation.
//! @return The perception level of most props, then the exceptions, e.g.
//!   "truth, red_cube: sensed", for reports.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string perceptionSummary(Simulation const& p_simulation);

} // namespace robotik
