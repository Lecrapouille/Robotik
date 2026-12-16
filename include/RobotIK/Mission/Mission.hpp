// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Mission.hpp
//! Runs a job in a robot work area. It chooses skills, shares devices, updates
//! the robot estimates, applies faults and plays the story.
//!
//! The cell is what exists (robots, objects, physics, truth); the mission is
//! what the robots do in it. A C++ program builds one from a
//! @ref robotik::CellDesc and a @ref robotik::MissionSpec (or calls
//! @ref robotik::StandaloneMission::open); the Package layer builds one from
//! a scenario file. Headless unless a @ref robotik::SceneView is given.
//!
//! @par Contract
//! - Promises: same descriptions and same seed, same run. The beliefs
//!   (@ref robotik::Mission::getBeliefs) are kept apart from the truth, which
//!   is read on the cell (@ref robotik::Mission::cell): the skills and the
//!   planner are compiled without the Cell layer (@c make @c check-layers).
//! - Expects: one @ref robotik::Mission::step per control period.
//! - Errors: descriptions that cannot be built throw @c std::runtime_error
//!   in the constructor (@ref robotik::StandaloneMission::open turns it into
//!   a @c Result); a name written in C++ that the world does not have throws
//!   @c std::invalid_argument (methods that start with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Common/TreeTypes.hpp"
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
class MissionDialog;

// ****************************************************************************
//! Robots of a cell doing a job together, replayable from a seed.
//!
//! The cell stores the actual world but makes no decisions. A mission adds the
//! controller, skill scheduling, world estimates, recovery tests and story. It
//! keeps the estimates used by skills separate from the actual state used for
//! checking results.
//!
//! When: a program runs a job, with or without files. A test or an
//! application builds it from a @ref CellDesc and a @ref MissionSpec
//! (@ref robotik::StandaloneMission::open); the Package layer builds it from
//! a scenario file.
//!
//! Each step performs these operations in order:
//! - apply faults;
//! - update the controller, which requests skills;
//! - start eligible skills and update running skills;
//! - advance the cell, including physics, sensors, perception, grasps and
//! contacts;
//! - update object estimates that use @c truth or @c noisy_truth sources;
//! - advance the story;
//! - call scenario logic @c act, @c simulate and @c observe.
//!
//! The same descriptions and seed reproduce the same run. @ref cell exposes
//! actual positions; a skill receives only its @ref RobotContext. For @c truth
//! or @c noisy_truth perception, the mission generates estimates from the
//! actual state. The report identifies this simulated source; see @ref
//! PerceptionSpec and @ref perceptionSummary.
//!
//! Limits: the mission does not judge a run (time limit, assertions): that
//! is the job of the @c Simulation of the Package layer. The controller stops
//! being ticked once it succeeds or fails (see @ref status), or when
//! @ref stopController is called; the physics keeps running.
//!
//! From tests/Examples/TestLayerExamples.cpp (TaskRunsOneSkill):
//! @code
//! robotik::StandaloneMission opened =
//!     robotik::require(robotik::StandaloneMission::open(std::move(desc)));
//! robotik::Mission& mission = opened.mission();
//! auto const raise = mission.skills().add<robotik::MoveJointSkill>(
//!     { .name = "Raise" }, "joint2", robotik::Radians(0.5));
//! mission.run(raise, robotik::Seconds(10.0));         // SkillState::Succeeded
//! mission.cell().requirePose("cube").position.x;      // truth, for a measure
//! @endcode
// ****************************************************************************
class Mission
{
public:

    Mission(Mission const&) = delete;
    Mission& operator=(Mission const&) = delete;

    // -------------------------------------------------------------------------
    //! Builds the cell, the beliefs, the scheduler and the controller; calls
    //! @ref ScenarioLogic::setup, then builds the physics of the cell, then
    //! resets with the seed of the mission.
    //! @param p_world ECS world receiving the entities; it must outlive the
    //!   mission.
    //! @param p_desc What exists: robots, objects, physics fidelity.
    //! @param p_spec What the robots must do: controller, faults, beliefs.
    //! @param p_view Rendering hooks, or null for a headless run.
    //! @param p_logic Scenario logic (skills, detectors, metrics); not owned,
    //!   it must outlive the mission.
    //! @throws std::runtime_error when a description breaks a rule of
    //!   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    Mission(compages::world::World& p_world,
            CellDesc p_desc,
            MissionSpec p_spec,
            SceneView* p_view = nullptr,
            ScenarioLogic* p_logic = nullptr);
    ~Mission();

    // --- Running -------------------------------------------------------------

    // -------------------------------------------------------------------------
    //! Advance the run by one step, in the order described above. @c
    //! RobotContext::dt is the time since the previous decision update. The
    //! first update uses @p p_dt. Decisions are not updated if the clock has
    //! not advanced; see @ref stalledSteps.
    //!
    //! @code
    //! while (mission.status() == robotik::Status::RUNNING ||
    //!        mission.status() == robotik::Status::IDLE)
    //!     mission.step(robotik::Seconds(0.01));
    //! @endcode
    //!
    //! @param p_dt Duration asked for the step (the physics step in a
    //!   simulation).
    //! @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Starts a new episode: the cell, the beliefs, the skills, the faults
    //! and the controller start again.
    //!
    //! @code
    //! mission.reset(robotik::Seed{ 42 });   // same seed, same episode
    //! @endcode
    //!
    //! @param p_seed Derives the prop layout ("world"), the faults
    //!   ("faults") and the sensor noise (one stream per sensor name).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    //! New episode with the seed of the mission.
    void reset()
    {
        reset(Seed{ m_spec.seed });
    }

    // -------------------------------------------------------------------------
    //! Requests a skill and steps until it ends: run one skill without a
    //! scenario logic, a tree or a planner.
    //!
    //! @code
    //! auto const raise = mission.skills().add<robotik::MoveJointSkill>(
    //!     { .name = "Raise" }, "joint2", robotik::Radians(0.5));
    //! mission.run(raise, robotik::Seconds(10.0));   // SkillState::Succeeded
    //! @endcode
    //!
    //! @param p_skill Skill registered on @ref skills.
    //! @param p_limit Simulated time allowed, from now.
    //! @param p_dt Step.
    //! @return The final state, or @c Waiting / @c Running at the limit.
    // -------------------------------------------------------------------------
    SkillState
    run(SkillId p_skill, Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Steps until the controller ends (behavior tree, plan, or the status of
    //! the scenario logic), or until the limit.
    //! @param p_limit Simulated time allowed, from now.
    //! @param p_dt Step.
    //! @return @ref status at the end: @c RUNNING at the limit.
    // -------------------------------------------------------------------------
    Status run(Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Ask the planner to reach a goal. It chooses actions from the PDDL domain
    //! and current estimates. The mission runs the skills connected through
    //! @ref planning. It can plan again if observed results differ from the
    //! plan. A scenario @c planner block calls this method.
    //!
    //! @code
    //! robotik::PlannerSpec goal;
    //! goal.domain = "pick_and_place.domain.pddl";
    //! goal.goal = { robotik::require(robotik::parseLiteral("(in red_cube box)")) };
    //! mission.achieve(goal);
    //! robotik::Status const done = mission.run(robotik::Seconds(60.0));
    //! @endcode
    //!
    //! @param p_spec Domain file, goal and settings of the planner.
    //! @throws std::runtime_error when the domain, the goal, the objects and
    //!   the bindings do not agree (every problem is listed), or when the
    //!   controller is a behavior tree.
    // -------------------------------------------------------------------------
    void achieve(PlannerSpec p_spec);

    // -------------------------------------------------------------------------
    //! Stops ticking the controller (behavior tree, plan); physics, sensors
    //! and scenario logic go on. Called when a run is judged over. Undone by
    //! @ref reset.
    // -------------------------------------------------------------------------
    void stopController()
    {
        m_controller_stopped = true;
    }

    // -------------------------------------------------------------------------
    //! Operator mode: physics and sensors keep running, the behavior tree,
    //! the scheduler, the scenario logic and the assertions do not. Joint
    //! commands then come from the teach pendant.
    //! @param p_on True to suspend, false to resume.
    // -------------------------------------------------------------------------
    void suspend(bool p_on)
    {
        m_suspended = p_on;
    }

    // --- The cell ------------------------------------------------------------

    // -------------------------------------------------------------------------
    //! @return The cell: the robots, the objects, the physics and the truth
    //!   (for the world side of a scenario and for measures, never for a
    //!   skill).
    // -------------------------------------------------------------------------
    [[nodiscard]] RoboticCell& cell()
    {
        return m_cell;
    }

    //! @copydoc cell()
    [[nodiscard]] RoboticCell const& cell() const
    {
        return m_cell;
    }


    // --- The decision side ---------------------------------------------------

    //! @return The scheduler of every skill of the world.
    [[nodiscard]] SkillScheduler& skills()
    {
        return *m_scheduler;
    }

    //! @return The scheduler, read only: states and trace, no request.
    [[nodiscard]] SkillScheduler const& skills() const
    {
        return *m_scheduler;
    }


    // -------------------------------------------------------------------------
    //! What the skills of one robot receive: the robot, the beliefs, the
    //! time, the team.
    //! @param p_id Robot entity id; empty for the only robot of the cell.
    //! @return Context of the robot.
    //! @throws std::invalid_argument if there is no such robot.
    //! @throws std::logic_error for an empty @p p_id in a cell with several
    //!   robots: there is no implicit robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotContext& requireContext(std::string_view p_id = {});

    // -------------------------------------------------------------------------
    //! What decides for the whole cell reads: the planner, the conditions of
    //! the behavior tree, the observers of the planner and the skills of the
    //! cell (@ref CellSkill). It holds the beliefs (one store for every
    //! robot), the time, the robots (@c team, read only) and the devices of
    //! the cell; it names no robot.
    //! @return The context of the cell, valid as long as the mission.
    // -------------------------------------------------------------------------
    [[nodiscard]] CellContext const& getCellContext() const
    {
        return m_cell_context;
    }

    // -------------------------------------------------------------------------
    //! @return Factory the behavior tree is built from. Skills registered
    //!   later under the same name replace a node added here. Include
    //!   @c RobotIK/Autonomy/Skills/SkillNodes.hpp to add your own nodes.
    // -------------------------------------------------------------------------
    [[nodiscard]] bt::NodeFactory& factory();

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
    //! @ref RoboticCell::addQuery; the story is built just after it, and
    //! refuses a keyword nobody added.
    //! @param p_action Keyword, options check and step.
    //! @throws std::invalid_argument when the keyword is built in
    //!   (@ref STORY_KEYWORDS) or added twice, or when @c play is null.
    //! @throws std::logic_error once the story is built (after setup).
    // -------------------------------------------------------------------------
    void addStoryAction(CustomStoryAction p_action);

    //! @return The faults of the scenario, to inject or clear by hand.
    // -------------------------------------------------------------------------
    //! The conversation with the people (section @c dialog: of the scenario):
    //! bind its C++ tools in @c ScenarioLogic::setup.
    //! @throws std::logic_error when the scenario has no @c dialog: section.
    // -------------------------------------------------------------------------
    [[nodiscard]] MissionDialog& dialog();

    //! @return The conversation, or null without @c dialog: section.
    [[nodiscard]] MissionDialog const* findDialog() const
    {
        return m_dialog.get();
    }

    [[nodiscard]] FaultInjector& faults()
    {
        return m_faults;
    }

    // -------------------------------------------------------------------------
    //! @return Observers and bindings of the PDDL planner. The scenario logic
    //!   fills them in @ref ScenarioLogic::setup; they are used when the
    //!   scenario controller is a @c planner (see @ref PlanningDomain).
    // -------------------------------------------------------------------------
    [[nodiscard]] PlanningDomain& planning()
    {
        return m_planning;
    }

    //! @copydoc planning()
    [[nodiscard]] PlanningDomain const& planning() const
    {
        return m_planning;
    }

    //! @return The planner controller, or null when the scenario has none.
    [[nodiscard]] PlanExecutor* planner()
    {
        return m_executor.get();
    }

    //! @return The planner controller, read only (reports, panels).
    [[nodiscard]] PlanExecutor const* planner() const
    {
        return m_executor.get();
    }

    //! @return The GRAFCET controller, or null when the scenario has none
    //!   (operator buttons: @ref GrafcetController::pulse).
    [[nodiscard]] GrafcetController* grafcet()
    {
        return m_grafcet.get();
    }

    //! @return The GRAFCET controller, read only (reports, panels).
    [[nodiscard]] GrafcetController const* grafcet() const
    {
        return m_grafcet.get();
    }

    // -------------------------------------------------------------------------
    //! @return Behavior tree, or null if the controller has none. With a
    //!   planner: the tree of the current plan. Include
    //!   @c RobotIK/Autonomy/Skills/SkillNodes.hpp to walk it.
    // -------------------------------------------------------------------------
    [[nodiscard]] bt::Tree const* tree() const;

    // -------------------------------------------------------------------------
    //! @return True when the person of @c dialog.user said every sentence
    //!   and the robot has nothing left to do for them (or asked a question
    //!   nobody will answer). False without @c user: lines.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isDialogDone() const;

    //! @return Controller status (behavior tree, planner, or scenario logic
    //!   without one); @c IDLE before the first tick.
    [[nodiscard]] Status status() const
    {
        return m_status;
    }


    // --- Beliefs: what the robots know ---------------------------------------

    // -------------------------------------------------------------------------
    //! The beliefs shared by the robots: where they think the objects are.
    //! The perception writes them from the sensors (or the mission, for a
    //! @c truth or @c noisy_truth prop); skills and observers read them
    //! through @ref RobotContext. Not the truth: compare with
    //! @c cell().requirePose to measure the perception.
    //!
    //! @code
    //! if (robotik::WorldObject const* cube = mission.getBeliefs().find("red_cube"))
    //!     double const believed_x = cube->position.x;
    //! @endcode
    //!
    //! @return The beliefs.
    // -------------------------------------------------------------------------
    [[nodiscard]] Beliefs& getBeliefs()
    {
        return m_beliefs;
    }

    //! @copydoc getBeliefs()
    [[nodiscard]] Beliefs const& getBeliefs() const
    {
        return m_beliefs;
    }


    //! @return Detectors run on every camera frame (empty by default).
    [[nodiscard]] PerceptionPipeline& perception()
    {
        return m_perception;
    }

    //! @copydoc perception()
    [[nodiscard]] PerceptionPipeline const& perception() const
    {
        return m_perception;
    }

    //! @return The camera whose frame gave the last detections of
    //!   @ref perception (a robot's or the cell's), or null before the
    //!   first frame: an interface draws the boxes on that picture only.
    [[nodiscard]] Camera const* getDetectionCamera() const
    {
        return m_detection_camera;
    }




    // -------------------------------------------------------------------------
    //! Copies the true prop positions into the @ref Beliefs, whatever
    //! their perception level. Used by the RL overlay (same observations as
    //! the headless environment). A mock of the perception: never call it
    //! from a skill.
    // -------------------------------------------------------------------------
    void observe();

    // --- Measures: metrics, conditions, queries ------------------------------

    // -------------------------------------------------------------------------
    //! Asks a query of the mission or of the cell from C++, without writing
    //! text.
    //!
    //! @code
    //! bool const done = mission.requireQuery("skill_succeeded", { "Pick" }) == 1.0;
    //! @endcode
    //!
    //! @param p_name Query name.
    //! @param p_args Its arguments.
    //! @return The answer; nothing when it has no value now.
    //! @throws std::invalid_argument for an unknown query, a wrong number of
    //!   arguments or an unknown entity.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double>
    requireQuery(std::string_view p_name,
                 std::vector<std::string> const& p_args) const;

    //! @return @c time, @c controller.success, the planner counters and the
    //!   plugin metrics, measured now.
    [[nodiscard]] Metrics metrics() const;

    // -------------------------------------------------------------------------
    //! The words a condition may use now: to read a condition once, then
    //! evaluate it at each step on @ref metrics. For a one-off question
    //! from a host, use @c Simulation::evaluate.
    //!
    //! @code
    //! robotik::Condition const placed = robotik::require(
    //!     robotik::compileCondition("(inside red_cube box)", mission.vocabulary()));
    //! bool const holds = robotik::evaluate(placed, mission.metrics()).holds;
    //! @endcode
    //!
    //! @return The metrics published now and every query, for
    //!   @ref compileCondition.
    // -------------------------------------------------------------------------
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

    //! @return What the robots were asked to do.
    [[nodiscard]] MissionSpec const& getSpec() const
    {
        return m_spec;
    }

    //! @return Seed of the current episode.
    [[nodiscard]] Seed seed() const
    {
        return m_seed;
    }

    //! @return What the actors do (events, sentences said, log), read only;
    //!   null when the world has no actor and the scenario no story.
    [[nodiscard]] Story const* story() const
    {
        return m_story.get();
    }

    //! @return True in operator mode (see @ref suspend).
    [[nodiscard]] bool suspended() const
    {
        return m_suspended;
    }

    //! @return True once the controller is no longer ticked.
    [[nodiscard]] bool controllerStopped() const
    {
        return m_controller_stopped;
    }

    // -------------------------------------------------------------------------
    //! @return Steps since the last reset where the clock did not move (the
    //!   decision side was not ticked). Zero in a simulation; on hardware, a
    //!   robot that sent no new reading.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint64_t stalledSteps() const
    {
        return m_stalled_steps;
    }

private:

    //! Feeds the beliefs from the camera frames of every robot.
    void connectPerception();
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
    //! Adds the generic skills (@c Home, @c Stop...) to the scheduler.
    void addSkills();
    //! Builds the behavior tree of the scenario, if it has one.
    void loadTree();
    //! Gives the time of the tick to the cell context and to each robot
    //! context.
    void setTime(Seconds p_time, Seconds p_dt);
    //! @ref beliefFrame from the true base: turns the truth into beliefs
    //! (perception fidelity @c truth and @c noisy_truth).
    [[nodiscard]] Pose trueBeliefFrame() const;
    //! Clock of the behavior trees and of the planner: the clock of the
    //! mission (@ref time), as the time point BlackThorn reads.
    [[nodiscard]] TreeClock treeClock() const;
    //! The queries of the mission: skills and beliefs.
    [[nodiscard]] std::vector<ConditionQuery> missionQueries() const;

    //! The robots, the objects, the physics and the truth.
    RoboticCell m_cell;
    //! What the robots were asked to do.
    MissionSpec m_spec;
    //! Scenario logic, not owned, or null.
    ScenarioLogic* m_logic = nullptr;
    //! Rendering hooks, or null.
    SceneView* m_view = nullptr;
    //! @ref CellContext::team: every robot of the cell.
    std::vector<Robot const*> m_team;
    //! Beliefs shared by the robots.
    Beliefs m_beliefs;
    //! What the planner, the tree conditions and the cell skills read.
    CellContext m_cell_context{ m_beliefs };
    //! Camera of the last frame given to the perception, or null.
    Camera const* m_detection_camera = nullptr;
    //! Detectors run on every camera frame.
    PerceptionPipeline m_perception;
    //! Scheduler of every skill.
    std::unique_ptr<SkillScheduler> m_scheduler;
    //! Faults of the scenario.
    FaultInjector m_faults;
    //! One per robot, in the order of the robots of the cell.
    std::vector<RobotContext> m_contexts;
    //! Where the beliefs about each prop come from, by id.
    std::map<std::string, PerceptionFidelity, std::less<>> m_perception_levels;
    //! The simulator feeds the beliefs of a prop or more.
    bool m_oracle = false;
    //! A prop or more is seen by the perception pipeline (gate its updates).
    bool m_any_sensed = true;
    //! Noise and misses of the noisy_truth level.
    Random m_perception_random;
    //! Factory of the behavior tree nodes.
    std::unique_ptr<bt::NodeFactory> m_factory;
    //! Blackboard of the behavior tree.
    std::shared_ptr<bt::Blackboard> m_blackboard;
    //! Behavior tree of the scenario, or null.
    std::unique_ptr<bt::Tree> m_tree;
    //! Last controller status.
    Status m_status = Status::IDLE;
    //! The controller is no longer ticked.
    bool m_controller_stopped = false;
    //! The decision side was ticked since the last reset.
    bool m_ticked = false;
    //! Clock at the last tick of the decision side.
    Seconds m_last_tick{};
    //! See @ref stalledSteps.
    std::uint64_t m_stalled_steps = 0U;
    //! Queries of the mission (the cell has its own).
    std::vector<ConditionQuery> m_queries;
    //! Seed of the episode.
    Seed m_seed;
    //! Teach pendant owns the joints; the scenario logic is frozen.
    bool m_suspended = false;
    //! Observers and bindings given by the scenario logic.
    PlanningDomain m_planning;
    //! After the factory and the scheduler it uses.
    std::unique_ptr<PlanExecutor> m_executor;
    //! GRAFCET of the scenario, or null. After the scheduler it uses.
    std::unique_ptr<GrafcetController> m_grafcet;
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
    //! The conversation with the people; null without @c dialog: section.
    std::unique_ptr<MissionDialog> m_dialog;
};

// ----------------------------------------------------------------------------
//! Frame of the beliefs in the world, as the robot believes it: the
//! estimated base of the robot when it is alone, the world itself when the
//! robots share the beliefs. A host draws a belief with
//! @c beliefFrame(mission) * belief; a skill uses @ref toBase instead.
//! @param p_mission The mission.
//! @return The frame of @c Mission::getBeliefs in the world.
// ----------------------------------------------------------------------------
[[nodiscard]] Pose beliefFrame(Mission const& p_mission);

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @param p_id Entity id.
//! @return Where the beliefs about prop or actor @p p_id come from
//!   (sensed, truth, noisy_truth); @c Sensed for other entities.
// ----------------------------------------------------------------------------
[[nodiscard]] PerceptionFidelity perceptionOf(Mission const& p_mission,
                                              std::string_view p_id);

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @return True when the simulator feeds the beliefs of a prop or more
//!   (see @ref PerceptionFidelity): written in the run report.
// ----------------------------------------------------------------------------
[[nodiscard]] bool hasOracle(Mission const& p_mission);

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @return The perception level of most props, then the exceptions, e.g.
//!   "truth, red_cube: sensed", for reports.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string perceptionSummary(Mission const& p_mission);

} // namespace robotik
