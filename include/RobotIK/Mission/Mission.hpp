// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Mission.hpp
/// A job for the robots of a cell: a controller that chooses the skills, a
/// scheduler that shares the devices, the beliefs of the robots, the faults
/// and the story, on top of a @ref robotik::RoboticCell.
///
/// The cell is what exists (robots, objects, physics, truth); the mission is
/// what the robots do in it. A C++ program builds one from a
/// @ref robotik::CellDesc and a @ref robotik::MissionSpec (or calls
/// @ref robotik::StandaloneMission::open); the Package layer builds one from
/// a scenario file. Headless unless a @ref robotik::SceneView is given.
///
/// @par Contract
/// - Promises: same descriptions and same seed, same run. The beliefs
///   (@ref robotik::Mission::worldModel) are kept apart from the truth, which
///   is read on the cell (@ref robotik::Mission::cell): the skills and the
///   planner are compiled without the Cell layer (@c make @c check-layers).
/// - Expects: one @ref robotik::Mission::step per control period.
/// - Errors: descriptions that cannot be built throw @c std::runtime_error
///   in the constructor (@ref robotik::StandaloneMission::open turns it into
///   a @c Result); a name written in C++ that the world does not have throws
///   @c std::invalid_argument (methods that start with @c require).
#pragma once

#include "RobotIK/Autonomy/Perception/Detector.hpp"
#include "RobotIK/Autonomy/Perception/WorldModel.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/RobotContext.hpp"
#include "RobotIK/Autonomy/SkillScheduler.hpp"
#include "RobotIK/Autonomy/Status.hpp"
#include "RobotIK/Autonomy/TreeTypes.hpp"
#include "RobotIK/Cell/RoboticCell.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Mission/Faults.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Mission/ScenarioLogic.hpp"
#include "RobotIK/Mission/Story/Story.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace compages::world
{
class World;
}

namespace robotik
{

class Story;

// ****************************************************************************
/// Robots of a cell doing a job together, replayable from a seed.
///
/// Why: the cell (@ref RoboticCell) knows where everything really is, but
/// decides nothing. A job needs a controller that chooses the next skill, a
/// scheduler that shares the devices, beliefs about the objects, faults to
/// test the recovery, and the people of the story. The mission puts these
/// parts together around one cell, and keeps the beliefs apart from the
/// truth.
///
/// When: a program runs a job, with or without files. A test or an
/// application builds it from a @ref CellDesc and a @ref MissionSpec
/// (@ref robotik::StandaloneMission::open); the Package layer builds it from
/// a scenario file.
///
/// How: each @ref step runs, in this order: the faults, the controller tick
/// (the behavior tree or the plan requests skills), the scheduler (it admits
/// and ticks the skills), the cell step (physics, sensors, perception into
/// the @ref WorldModel, grasps), the truth beliefs of the @c truth and
/// @c noisy_truth props, the story, and the scenario logic (@c act,
/// @c simulate, @c observe).
///
/// Guarantees: the same descriptions and the same seed give the same run.
/// The truth is on @ref cell; a skill sees only its @ref RobotContext. When
/// the perception fidelity of an object is @c truth or @c noisy_truth
/// (@ref PerceptionSpec), the mission writes its belief from the truth, as a
/// mock of the detectors, and the run report says so
/// (@ref perceptionSummary).
///
/// Limits: the mission does not judge a run (time limit, assertions): that
/// is the job of the @c Simulation of the Package layer. The controller stops
/// being ticked once it succeeds or fails (see @ref status), or when
/// @ref stopController is called; the physics keeps running.
///
/// From tests/Examples/TestLayerExamples.cpp (TaskRunsOneSkill):
/// @code
/// robotik::StandaloneMission opened =
///     robotik::require(robotik::StandaloneMission::open(std::move(desc)));
/// robotik::Mission& mission = opened.mission();
/// auto const raise = mission.skills().add<robotik::MoveJointSkill>(
///     { .name = "Raise" }, "joint2", 0.5);
/// mission.run(raise, robotik::Seconds(10.0));         // SkillState::Succeeded
/// mission.cell().requirePose("cube").position.x;      // truth, for a measure
/// @endcode
// ****************************************************************************
class Mission
{
public:

    Mission(Mission const&) = delete;
    Mission& operator=(Mission const&) = delete;

    // -------------------------------------------------------------------------
    /// Builds the cell, the beliefs, the scheduler and the controller; calls
    /// @ref ScenarioLogic::setup, then builds the physics of the cell, then
    /// resets with the seed of the mission.
    /// @param p_world ECS world receiving the entities; it must outlive the
    ///   mission.
    /// @param p_desc What exists: robots, objects, physics fidelity.
    /// @param p_spec What the robots must do: controller, faults, beliefs.
    /// @param p_view Rendering hooks, or null for a headless run.
    /// @param p_logic Scenario logic (skills, detectors, metrics); not owned,
    ///   it must outlive the mission.
    /// @throws std::runtime_error when a description breaks a rule of
    ///   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    Mission(compages::world::World& p_world,
            CellDesc p_desc,
            MissionSpec p_spec,
            SceneView* p_view = nullptr,
            ScenarioLogic* p_logic = nullptr);
    ~Mission();

    // --- Running -------------------------------------------------------------

    // -------------------------------------------------------------------------
    /// Advances the run by one step (see the class comment for the order).
    /// The decision side gets as @c RobotContext::dt the time measured since
    /// its last tick (@p p_dt for the first one), and is not ticked when the
    /// clock did not move (see @ref stalledSteps).
    ///
    /// @code
    /// while (mission.status() == robotik::Status::RUNNING ||
    ///        mission.status() == robotik::Status::IDLE)
    ///     mission.step(robotik::Seconds(0.01));
    /// @endcode
    ///
    /// @param p_dt Duration asked for the step (the physics step in a
    ///   simulation).
    /// @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

    // -------------------------------------------------------------------------
    /// Starts a new episode: the cell, the beliefs, the skills, the faults
    /// and the controller start again.
    ///
    /// @code
    /// mission.reset(robotik::Seed{ 42 });   // same seed, same episode
    /// @endcode
    ///
    /// @param p_seed Derives the prop layout ("world"), the faults
    ///   ("faults") and the sensor noise (one stream per sensor name).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    /// New episode with the seed of the mission.
    void reset()
    {
        reset(Seed{ m_spec.seed });
    }

    // -------------------------------------------------------------------------
    /// Requests a skill and steps until it ends: run one skill without a
    /// scenario logic, a tree or a planner.
    ///
    /// @code
    /// auto const raise = mission.skills().add<robotik::MoveJointSkill>(
    ///     { .name = "Raise" }, "joint2", 0.5);
    /// mission.run(raise, robotik::Seconds(10.0));   // SkillState::Succeeded
    /// @endcode
    ///
    /// @param p_skill Skill registered on @ref skills.
    /// @param p_limit Simulated time allowed, from now.
    /// @param p_dt Step.
    /// @return The final state, or @c Waiting / @c Running at the limit.
    // -------------------------------------------------------------------------
    SkillState
    run(SkillId p_skill, Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    /// Steps until the controller ends (behavior tree, plan, or the status of
    /// the scenario logic), or until the limit.
    /// @param p_limit Simulated time allowed, from now.
    /// @param p_dt Step.
    /// @return @ref status at the end: @c RUNNING at the limit.
    // -------------------------------------------------------------------------
    Status run(Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    /// Reaches a goal without writing a sequence of skills: the planner finds
    /// the actions in the PDDL domain, the mission runs them with the skills
    /// of the bindings (@ref planning) and plans again when the beliefs
    /// disagree. The @c planner block of a scenario calls it.
    ///
    /// @code
    /// robotik::PlannerSpec goal;
    /// goal.domain = "pick_and_place.domain.pddl";
    /// goal.goal = { robotik::require(robotik::parseLiteral("(in red_cube box)")) };
    /// mission.achieve(goal);
    /// robotik::Status const done = mission.run(robotik::Seconds(60.0));
    /// @endcode
    ///
    /// @param p_spec Domain file, goal and settings of the planner.
    /// @throws std::runtime_error when the domain, the goal, the objects and
    ///   the bindings do not agree (every problem is listed), or when the
    ///   controller is a behavior tree.
    // -------------------------------------------------------------------------
    void achieve(PlannerSpec p_spec);

    // -------------------------------------------------------------------------
    /// Stops ticking the controller (behavior tree, plan); physics, sensors
    /// and scenario logic go on. Called when a run is judged over. Undone by
    /// @ref reset.
    // -------------------------------------------------------------------------
    void stopController()
    {
        m_controller_stopped = true;
    }

    // -------------------------------------------------------------------------
    /// Operator mode: physics and sensors keep running, the behavior tree,
    /// the scheduler, the scenario logic and the assertions do not. Joint
    /// commands then come from the teach pendant.
    /// @param p_on True to suspend, false to resume.
    // -------------------------------------------------------------------------
    void suspend(bool p_on)
    {
        m_suspended = p_on;
    }

    // --- The cell ------------------------------------------------------------

    // -------------------------------------------------------------------------
    /// @return The cell: the robots, the objects, the physics and the truth
    ///   (for the world side of a scenario and for measures, never for a
    ///   skill).
    // -------------------------------------------------------------------------
    [[nodiscard]] RoboticCell& cell()
    {
        return m_cell;
    }

    /// @copydoc cell()
    [[nodiscard]] RoboticCell const& cell() const
    {
        return m_cell;
    }

    /// @return Time of the mission since the reset (the clock of the cell).
    [[nodiscard]] Seconds time() const
    {
        return m_cell.time();
    }

    // --- The decision side ---------------------------------------------------

    /// @return The scheduler of every skill of the world.
    [[nodiscard]] SkillScheduler& skills()
    {
        return *m_scheduler;
    }

    /// @return The scheduler, read only: states and trace, no request.
    [[nodiscard]] SkillScheduler const& skills() const
    {
        return *m_scheduler;
    }

    /// @return Context of the first robot: what its skills receive.
    [[nodiscard]] RobotContext& context()
    {
        return m_contexts.front();
    }

    // -------------------------------------------------------------------------
    /// What the skills of one robot receive: the robot, the beliefs, the
    /// time, the team.
    /// @param p_id Robot entity id.
    /// @return Context of the robot.
    /// @throws std::invalid_argument if there is no such robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotContext& requireContext(std::string_view p_id);

    // -------------------------------------------------------------------------
    /// @return Factory the behavior tree is built from. Skills registered
    ///   later under the same name replace a node added here. Include
    ///   @c RobotIK/Autonomy/Skills/SkillNodes.hpp to add your own nodes.
    // -------------------------------------------------------------------------
    [[nodiscard]] bt::NodeFactory& factory();

    // -------------------------------------------------------------------------
    /// Adds a keyword to the actions a story may use: a door that opens, a
    /// belt that jams. Call it in @ref ScenarioLogic::setup, as
    /// @ref RoboticCell::addQuery; the story is built just after it, and
    /// refuses a keyword nobody added.
    /// @param p_action Keyword, options check and step.
    /// @throws std::invalid_argument when the keyword is built in
    ///   (@ref STORY_KEYWORDS) or added twice, or when @c play is null.
    /// @throws std::logic_error once the story is built (after setup).
    // -------------------------------------------------------------------------
    void addStoryAction(CustomStoryAction p_action);

    /// @return The faults of the scenario, to inject or clear by hand.
    [[nodiscard]] FaultInjector& faults()
    {
        return m_faults;
    }

    // -------------------------------------------------------------------------
    /// @return Observers and bindings of the PDDL planner. The scenario logic
    ///   fills them in @ref ScenarioLogic::setup; they are used when the
    ///   scenario controller is a @c planner (see @ref PlanningDomain).
    // -------------------------------------------------------------------------
    [[nodiscard]] PlanningDomain& planning()
    {
        return m_planning;
    }

    /// @return The planner controller, or null when the scenario has none.
    [[nodiscard]] PlanExecutor* planner()
    {
        return m_executor.get();
    }

    /// @return The planner controller, read only (reports, panels).
    [[nodiscard]] PlanExecutor const* planner() const
    {
        return m_executor.get();
    }

    // -------------------------------------------------------------------------
    /// @return Behavior tree, or null if the controller has none. With a
    ///   planner: the tree of the current plan. Include
    ///   @c RobotIK/Autonomy/Skills/SkillNodes.hpp to walk it.
    // -------------------------------------------------------------------------
    [[nodiscard]] bt::Tree const* tree() const;

    /// @return Controller status (behavior tree, planner, or scenario logic
    ///   without one); @c IDLE before the first tick.
    [[nodiscard]] Status status() const
    {
        return m_status;
    }

    /// @return Scenario logic, or null.
    [[nodiscard]] ScenarioLogic* logic() const
    {
        return m_logic;
    }

    // --- Beliefs: what the robots know ---------------------------------------

    // -------------------------------------------------------------------------
    /// The beliefs shared by the robots: where they think the objects are.
    /// The perception writes them from the sensors (or the mission, for a
    /// @c truth or @c noisy_truth prop); skills and observers read them
    /// through @ref RobotContext. Not the truth: compare with
    /// @c cell().requirePose to measure the perception.
    ///
    /// @code
    /// if (robotik::WorldObject const* cube = mission.worldModel().find("red_cube"))
    ///     double const believed_x = cube->position.x;
    /// @endcode
    ///
    /// @return The beliefs.
    // -------------------------------------------------------------------------
    [[nodiscard]] WorldModel& worldModel()
    {
        return m_world_model;
    }

    /// @copydoc worldModel()
    [[nodiscard]] WorldModel const& worldModel() const
    {
        return m_world_model;
    }

    // -------------------------------------------------------------------------
    /// @return Frame of the beliefs in the world, as the robot believes it:
    ///   the estimated base of the robot when it is alone, the world itself
    ///   when the robots share them (a skill then uses its own base:
    ///   @c robot.getBase().pose.inverse() * belief).
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose beliefFrame() const;

    /// @return Detectors run on every camera frame (empty by default).
    [[nodiscard]] PerceptionPipeline& perception()
    {
        return m_perception;
    }

    /// @copydoc perception()
    [[nodiscard]] PerceptionPipeline const& perception() const
    {
        return m_perception;
    }

    /// @return Where the beliefs about prop @p p_id come from (sensed,
    ///   truth, noisy_truth).
    [[nodiscard]] PerceptionFidelity perceptionOf(std::string_view p_id) const;

    // -------------------------------------------------------------------------
    /// @return The perception level of most props, then the exceptions, e.g.
    ///   "truth, red_cube: sensed", for reports.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string perceptionSummary() const;

    /// @return True when the simulator feeds the beliefs of a prop or more
    ///   (see @ref PerceptionFidelity).
    [[nodiscard]] bool oracle() const
    {
        return m_oracle;
    }

    // -------------------------------------------------------------------------
    /// Copies the true prop positions into the @ref WorldModel, whatever
    /// their perception level. Used by the RL overlay (same observations as
    /// the headless environment). A mock of the perception: never call it
    /// from a skill.
    // -------------------------------------------------------------------------
    void observe();

    // --- Measures: metrics, conditions, queries ------------------------------

    // -------------------------------------------------------------------------
    /// Value of a metric or of a world query, written as in a condition:
    /// @c time, @c controller.success, plugin metrics, a query of the cell
    /// (@ref RoboticCell::requireQuery) or of the mission
    /// (@c (skill_started name), @c (skill_succeeded name),
    /// @c (skill_failed name), @c (believed literal), @c (belief_error e),
    /// the queries of the story).
    ///
    /// @code
    /// double const d = mission.requireQuery("(distance robot.tcp red_cube)").value();
    /// @endcode
    ///
    /// @param p_term Metric name or query.
    /// @return The value; nothing when it has no value now.
    /// @throws std::invalid_argument for an unknown name, a wrong number of
    ///   arguments or an unknown entity.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double>
    requireQuery(std::string_view p_term) const;

    // -------------------------------------------------------------------------
    /// Asks a query of the mission or of the cell from C++, without writing
    /// text.
    ///
    /// @code
    /// bool const done = mission.requireQuery("skill_succeeded", { "Pick" }) == 1.0;
    /// @endcode
    ///
    /// @param p_name Query name.
    /// @param p_args Its arguments.
    /// @return The answer; nothing when it has no value now.
    /// @throws std::invalid_argument for an unknown query, a wrong number of
    ///   arguments or an unknown entity.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double>
    requireQuery(std::string_view p_name,
                 std::vector<std::string> const& p_args) const;

    // -------------------------------------------------------------------------
    /// Reads a condition once, to evaluate it at each step.
    ///
    /// @code
    /// robotik::Condition const placed =
    ///     robotik::require(mission.compile("(inside red_cube box)"));    // once
    /// bool const holds = robotik::evaluate(placed, mission.metrics()).holds; // each step
    /// @endcode
    ///
    /// @param p_text E.g. @c "(inside red_cube box)".
    /// @return The condition; fails on an unknown name (see Condition.hpp).
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Condition> compile(std::string_view p_text) const;

    // -------------------------------------------------------------------------
    /// Reads and evaluates a condition now (a one-off question; at each step,
    /// @ref compile once and call @ref robotik::evaluate).
    /// @param p_condition E.g. @c "(inside red_cube box)".
    /// @return What was measured and whether it holds; @c known false and
    ///   the reason when the condition does not compile.
    // -------------------------------------------------------------------------
    [[nodiscard]] Evaluation evaluate(std::string_view p_condition) const;

    /// @return @c time, @c controller.success, the planner counters and the
    ///   plugin metrics, measured now.
    [[nodiscard]] Metrics metrics() const;

    /// @return The metrics published now and every query, for
    ///   @ref compileCondition.
    [[nodiscard]] ConditionVocabulary vocabulary() const;

    // -------------------------------------------------------------------------
    /// A trajectory of the scenario, ready for a robot: the poses of a
    /// cartesian one are moved into the base frame of the robot (their frame
    /// placed where the world file says) and its @c frame becomes the robot
    /// id; a joint one is returned as it is. Give it to a
    /// @ref TrajectoryPlayer or to @ref toJoint, or take its poses with
    /// @ref toPoses.
    /// @param p_name Key under @c trajectories: in the scenario.
    /// @param p_robot Robot id; empty for the first robot.
    /// @return The trajectory.
    /// @throws std::invalid_argument for an unknown trajectory, robot or
    ///   frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Trajectory requireTrajectory(std::string_view p_name,
                                               std::string_view p_robot = {}) const;

    // --- Getters -------------------------------------------------------------

    /// @return What the robots were asked to do.
    [[nodiscard]] MissionSpec const& getSpec() const
    {
        return m_spec;
    }

    /// @return Seed of the current episode.
    [[nodiscard]] Seed seed() const
    {
        return m_seed;
    }

    /// @return What the actors do (events, sentences said, log), read only;
    ///   null when the world has no actor and the scenario no story.
    [[nodiscard]] Story const* story() const
    {
        return m_story.get();
    }

    /// @return True in operator mode (see @ref suspend).
    [[nodiscard]] bool suspended() const
    {
        return m_suspended;
    }

    /// @return True once the controller is no longer ticked.
    [[nodiscard]] bool controllerStopped() const
    {
        return m_controller_stopped;
    }

    // -------------------------------------------------------------------------
    /// @return Steps since the last reset where the clock did not move (the
    ///   decision side was not ticked). Zero in a simulation; on hardware, a
    ///   robot that sent no new reading.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint64_t stalledSteps() const
    {
        return m_stalled_steps;
    }

private:

    /// Feeds the beliefs from the camera frames of every robot.
    void connectPerception();
    /// Writes the beliefs of the props at the truth or noisy_truth level.
    void perceiveTruth();
    /// Puts the sentences of the robot speakers in the story.
    void speak();
    /// Gives the microphones the sentences said in their range.
    void hear();
    /// Adds the generic skills (@c Home, @c Stop...) to the scheduler.
    void addSkills();
    /// Builds the behavior tree of the scenario, if it has one.
    void loadTree();
    /// @ref beliefFrame from the true base: turns the truth into beliefs
    /// (perception fidelity @c truth and @c noisy_truth).
    [[nodiscard]] Pose trueBeliefFrame() const;
    /// Clock of the behavior trees and of the planner: the clock of the
    /// mission (@ref time), as the time point BlackThorn reads.
    [[nodiscard]] TreeClock treeClock() const;
    /// The queries of the mission: skills and beliefs.
    [[nodiscard]] std::vector<ConditionQuery> missionQueries() const;
    /// Adds the queries of the story: event_done, said, at...
    void storyQueries(std::vector<ConditionQuery>& p_queries) const;

    /// The robots, the objects, the physics and the truth.
    RoboticCell m_cell;
    /// What the robots were asked to do.
    MissionSpec m_spec;
    /// Scenario logic, not owned, or null.
    ScenarioLogic* m_logic = nullptr;
    /// Rendering hooks, or null.
    SceneView* m_view = nullptr;
    /// @ref RobotContext::team — every robot when there are several.
    std::vector<Robot const*> m_team;
    /// Beliefs shared by the robots.
    WorldModel m_world_model;
    /// Detectors run on every camera frame.
    PerceptionPipeline m_perception;
    /// Scheduler of every skill.
    std::unique_ptr<SkillScheduler> m_scheduler;
    /// Faults of the scenario.
    FaultInjector m_faults;
    /// One per robot, in the order of the robots of the cell.
    std::vector<RobotContext> m_contexts;
    /// Where the beliefs about each prop come from, by id.
    std::map<std::string, PerceptionFidelity, std::less<>> m_perception_levels;
    /// The simulator feeds the beliefs of a prop or more.
    bool m_oracle = false;
    /// A prop or more is seen by the perception pipeline (gate its updates).
    bool m_any_sensed = true;
    /// Noise and misses of the noisy_truth level.
    Random m_perception_random;
    /// Factory of the behavior tree nodes.
    std::unique_ptr<bt::NodeFactory> m_factory;
    /// Blackboard of the behavior tree.
    std::shared_ptr<bt::Blackboard> m_blackboard;
    /// Behavior tree of the scenario, or null.
    std::unique_ptr<bt::Tree> m_tree;
    /// Last controller status.
    Status m_status = Status::IDLE;
    /// The controller is no longer ticked.
    bool m_controller_stopped = false;
    /// The decision side was ticked since the last reset.
    bool m_ticked = false;
    /// Clock at the last tick of the decision side.
    Seconds m_last_tick{};
    /// See @ref stalledSteps.
    std::uint64_t m_stalled_steps = 0U;
    /// Queries of the mission (the cell has its own).
    std::vector<ConditionQuery> m_queries;
    /// Seed of the episode.
    Seed m_seed;
    /// Teach pendant owns the joints; the scenario logic is frozen.
    bool m_suspended = false;
    /// Observers and bindings given by the scenario logic.
    PlanningDomain m_planning;
    /// After the factory and the scheduler it uses.
    std::unique_ptr<PlanExecutor> m_executor;
    /// Keywords the scenario logic added to the story; before the story,
    /// which keeps pointers on them.
    std::vector<CustomStoryAction> m_story_actions;
    /// What the actors do; null when the world has no actor and the
    /// scenario no story.
    std::unique_ptr<Story> m_story;
    /// Sentences of the story already given to the microphones.
    std::size_t m_heard = 0U;
};

} // namespace robotik
