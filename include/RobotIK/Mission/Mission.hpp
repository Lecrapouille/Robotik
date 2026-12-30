// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Mission.hpp
//! Runs a job in a robotic cell: it chooses the skills, shares the
//! devices, updates what the robots believe and talks with the people. It
//! works the same on real robots and in the simulator.
//!
//! The cell is what moves (@ref robotik::RoboticCell: robots, devices,
//! clock); the mission is what the robots do. On real robots a program
//! builds one on its cell; in the simulator the Package layer builds a
//! @c SimulatedMission, which adds physics and ground truth, the story of
//! the people and the faults around this class.
//!
//! @par Contract
//! - Promises: the mission reads no truth: its beliefs come from the
//!   cameras (@ref robotik::Mission::perception) and from what the skills
//!   write; it is compiled without the Cell, Sim and Backends layers
//!   (@c make @c check-layers) and links with librobotik-autonomy.
//! - Expects: the skills and the observers are added, then
//!   @ref robotik::Mission::start is called once (the first
//!   @ref robotik::Mission::step or @ref robotik::Mission::submit calls it),
//!   then one @ref robotik::Mission::step per control period.
//! - Errors: descriptions that cannot be built (a behavior tree, a GRAFCET,
//!   a domain) throw @c std::runtime_error in @ref robotik::Mission::start;
//!   a name written in C++ that the cell does not have throws
//!   @c std::invalid_argument (methods that start with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"
#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Common/TreeTypes.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class CameraFeed;
class MethodRunner;
class MissionDialog;
class Supervisor;

// ****************************************************************************
//! What a mission does now, and why: for a report, a panel, a test. It reads,
//! it commands nothing. The pointers live as long as the mission does not
//! step.
//!
//! @code
//! for (robotik::Attempt const& attempt : mission.diagnostics().attempts)
//!     std::cout << robotik::toString(attempt) << '\n';
//! @endcode
// ****************************************************************************
struct Diagnostics
{
    //! The goals and their order; null when the mission has none to reach
    //! (@ref hasGoals).
    Agenda const* agenda = nullptr;
    //! Each try to reach a goal since the reset: which recipe or plan, and
    //! how it ended.
    std::span<Attempt const> attempts{};
    //! The planner, its plan and its searches; null as @ref agenda, or
    //! before @ref Mission::start.
    PlanExecutor const* planner = nullptr;
    //! The GRAFCET in progress, or null.
    GrafcetController const* grafcet = nullptr;
    //! The behavior tree in progress, the one of a plan included, or null.
    //! Include @c RobotIK/Autonomy/Skills/SkillNodes.hpp to walk it.
    bt::Tree const* tree = nullptr;
    //! The camera whose frame gave the last detections of
    //! @ref Mission::perception (a robot's or the cell's), or null before the
    //! first frame: an interface draws the boxes on that picture only.
    Camera const* detection_camera = nullptr;
    //! Steps since the last reset where the clock did not move (the decision
    //! side was not ticked). Zero in a simulation; on hardware, a robot that
    //! sent no new reading.
    std::uint64_t stalled_steps = 0U;
};

// ****************************************************************************
//! Robots of a cell doing a job together, replayable from a seed.
//!
//! Why: the decision of a job (which skill now, what the robots believe,
//! what a person asked) is the same on real robots and in the simulator.
//! This class holds it, on a @ref RoboticCell: it never reads the truth, it
//! needs no physics and no ECS world.
//!
//! When: a program runs a job on real robots (its cell has the drivers),
//! or a test runs one on robots without physics. In the simulator, use
//! @c SimulatedMission (Package layer), which derives from this class.
//!
//! How: each step performs these operations in order:
//! - before the decision, the simulation may inject its faults;
//! - update the controller (behavior tree, planner or GRAFCET), which
//!   requests skills;
//! - start eligible skills and update running skills;
//! - step the cell: commands out, physics (in a simulation), measures in,
//!   sensors, cameras to beliefs;
//! - the dialog hears the microphones and answers with the speaker;
//! - the simulation plays its story and its scenario logic.
//!
//! The same descriptions and seed reproduce the same run.
//!
//! Limits: the mission does not judge a run (time limit, assertions): that
//! is the job of the @c Simulation of the Package layer. The controller
//! stops being ticked once it succeeds or fails (see @ref status), or when
//! @ref stopController is called; the robots keep running.
//!
//! A program says what the robot can do and see, then what it wants:
//! @code
//! robotik::RoboticCell cell;
//! cell.addRobot("arm", urdf).connect(std::move(driver)); // a real driver
//! robotik::MissionSpec spec;
//! spec.knowledge.domain = "room.domain.pddl";
//! robotik::Mission mission(cell, spec, objects);
//! mission.skills().add({ .name = "Pick(?toy)" }, makePick);
//! mission.planning().observe("holding", robotik::observers::isHolding);
//! auto const goal = mission.submit("(holding ball)").take();
//! while (!robotik::isOver(*mission.goalState(goal)))
//!     mission.step(robotik::Seconds(0.01));
//! @endcode
// ****************************************************************************
class Mission: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! Builds the beliefs, the scheduler and the dialog on a cell. Add the
    //! skills, the detectors and the planner bindings, then call
    //! @ref start.
    //! @param p_cell The robots; it must outlive the mission. Its robots and
    //!   devices are added: the mission adds none.
    //! @param p_spec What the robots must do: controller, beliefs, dialog.
    //! @param p_entities What the planner and the dialog may name: objects,
    //!   places, people, with their kind and their words.
    //! @param p_cell_id Name of the work area (@ref CellContext::id).
    //! @throws std::invalid_argument when the decision period is negative or
    //!   not finite.
    // -------------------------------------------------------------------------
    Mission(RoboticCell& p_cell,
            MissionSpec p_spec,
            std::vector<PlanningEntity> p_entities = {},
            std::string p_cell_id = {});
    virtual ~Mission();

    // --- 1. Run: what a program calls ------------------------------------------

    // -------------------------------------------------------------------------
    //! Activates the robots, adds the skills @c Home and @c Stop, reads the
    //! domain and its rules, checks the role, builds the tree or the GRAFCET,
    //! starts the dialog, then resets with the seed of the mission. Does
    //! nothing the second time. @ref step, @ref run and @ref submit call it.
    //! @throws std::runtime_error when a file does not agree with the world or
    //!   with the C++ code. The mission cannot start any more: build another
    //!   one.
    //! @throws std::logic_error when the start failed before.
    // -------------------------------------------------------------------------
    void start();

    // -------------------------------------------------------------------------
    //! Advance the run by one step, in the order described above. @c
    //! RobotContext::dt is the time since the previous decision update. The
    //! first update uses @p p_dt. Decisions are not updated if the clock has
    //! not advanced; see @ref Diagnostics::stalled_steps. With a decision period
    //! (@c MissionSpec::controller.decision_period), the tree, the planner or
    //! the role decides once the period went by; the skills and the robots
    //! move at each step in between. Calls @ref start first if it was not called.
    //!
    //! @code
    //! while (mission.status() == robotik::Status::RUNNING ||
    //!        mission.status() == robotik::Status::IDLE)
    //!     mission.step(robotik::Seconds(0.01));
    //! @endcode
    //!
    //! @param p_dt Duration asked for the step (the control period).
    //! @return What the robots did: @c UNHEALTHY when a backend lost its
    //!   robot (its actuators are in their safe state and its skills see a
    //!   fault, see @ref RoboticCell::healthStatus); a supervisor decides
    //!   what follows (stop, wait for the link, call an operator).
    //! @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt);

    //! @return How the mission goes (goals, behavior tree, GRAFCET, or scenario
    //!   logic without them); @c IDLE before the first decision.
    [[nodiscard]] Status status() const
    {
        return m_status;
    }

    // -------------------------------------------------------------------------
    //! Starts a new episode: the robots, the beliefs, the skills and the
    //! controller start again.
    //!
    //! @code
    //! mission.reset(robotik::Seed{ 42 });   // same seed, same episode
    //! @endcode
    //!
    //! @param p_seed Seed of the episode (a simulation derives the layout,
    //!   the faults and the sensor noise from it).
    // -------------------------------------------------------------------------
    virtual void reset(Seed p_seed);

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
    //! @param p_limit Time allowed on the clock of the cell, from now.
    //! @param p_dt Step.
    //! @return The final state, or @c Waiting / @c Running at the limit.
    // -------------------------------------------------------------------------
    SkillState
    run(SkillId p_skill, Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Reaches one goal, and waits for it: a script, a test, a tutorial. A
    //! robot that serves several persons uses @ref submit and @ref step.
    //!
    //! @code
    //! if (auto const done = mission.run("(sorted apple)", 60.0_s); !done)
    //!     std::cerr << done.error() << '\n';
    //! // Any clean cup, whichever: the planner chooses it.
    //! mission.run("(exists (?c - cup) (and (clean ?c) (on ?c table1)))", 60.0_s);
    //! @endcode
    //!
    //! @param p_goal The goal, as for @ref submit.
    //! @param p_limit Time allowed on the clock of the cell, from now; the
    //!   goal is cancelled after it, and the call waits until the skills it
    //!   cancelled have stopped (@ref SkillSpec::stop_timeout at most). It does
    //!   not wait while the mission is suspended (@ref suspend): these skills
    //!   end after the operator.
    //! @param p_dt Step.
    //! @return Nothing once the goal is reached, else why it is not.
    // -------------------------------------------------------------------------
    Result<void>
    run(std::string_view p_goal, Seconds p_limit, Seconds p_dt = Seconds(0.01));
    //! Same, for a goal made in C++.
    Result<void>
    run(Goal p_goal, Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Steps until the controller ends (behavior tree, plan, or the status of
    //! the scenario logic), or until the limit.
    //! @param p_limit Time allowed on the clock of the cell, from now.
    //! @param p_dt Step.
    //! @return @ref status at the end: @c RUNNING at the limit.
    // -------------------------------------------------------------------------
    Status run(Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Gives a goal: the agenda does it when its turn comes, with a recipe or
    //! with the planner, and asks a person when something is missing. The
    //! program does not wait. It is the only way to give a goal: a person, a
    //! scenario and a program use the same one.
    //!
    //! @code
    //! robotik::GoalId const box =
    //!     mission.submit("(in red_cube box)").take();
    //! while (!robotik::isOver(*mission.goalState(box)))
    //!     mission.step(dt);
    //! @endcode
    //!
    //! @param p_goal What to reach.
    //! @param p_speaker Who asked, told the result; empty: the program.
    //! @return The number of the goal, or why it cannot be one: a behavior
    //!   tree or a GRAFCET drives the robots, a literal does not fit the
    //!   domain, too many goals wait. The first goal starts the mission: what
    //!   @ref start refuses is an answer here, not an exception.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<GoalId> submit(Goal p_goal,
                                        std::string p_speaker = {});

    //! Same, for a goal written in PDDL (@ref parseGoal): a literal, several
    //! with @c (and ...), any object with @c (on ?cup table1), the one of table2
    //! with @c (and (now (on ?c table2)) (on ?c table1)).
    [[nodiscard]] Result<GoalId> submit(std::string_view p_goal);

    // -------------------------------------------------------------------------
    //! Drops a goal: its skills are cancelled now and end as they must
    //! (@ref Skill::stopping), the other goals stay.
    //! @return False when it is over already, or unknown.
    // -------------------------------------------------------------------------
    bool cancel(GoalId p_goal);

    //! Drops every goal, in progress and waiting; the robot then keeps what it
    //! must keep, and rests.
    void cancel();

    // -------------------------------------------------------------------------
    //! The answer to "which one?", for an interface with buttons: with a
    //! dialog, several objects may fit what @ref Goal::now says, the robot asks
    //! a person, and the words of the person come here too. Without a dialog
    //! the goal fails and names them.
    //! @param p_object One of the objects asked about; empty: any of them.
    //! @return False when no goal waits for it.
    // -------------------------------------------------------------------------
    bool choose(std::string_view p_object);

    // -------------------------------------------------------------------------
    //! @return Where a goal is, or nothing (@ref Agenda::state).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<GoalState> goalState(GoalId p_goal) const;

    // -------------------------------------------------------------------------
    //! @param p_goal The same text as for @ref submit: @c "(tidy red_brick)",
    //!   or @c "(on ?cup table1)", is there a cup on this table?
    //! @return Whether the robot believes it now; why the text cannot be read
    //!   (unknown predicate, no domain, not started).
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Truth> evaluate(std::string_view p_goal) const;
    //! Same, for a goal made in C++.
    [[nodiscard]] Result<Truth> evaluate(Goal p_goal) const;

    // -------------------------------------------------------------------------
    //! Finds the objects that fit a description, now.
    //! @code
    //! // The red cups of this table.
    //! auto const found = mission.query("(and (red ?c) (on ?c table2))");
    //! for (robotik::Match const& match : robotik::require(found))
    //!     std::cout << match.objects.at("c") << '\n';
    //! @endcode
    //! @param p_goal The same text as for @ref submit.
    //! @return Each choice of objects (@ref Knowledge::query), true or unknown;
    //!   why the text cannot be read.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::vector<Match>>
    query(std::string_view p_goal) const;
    //! Same, for a goal made in C++.
    [[nodiscard]] Result<std::vector<Match>> query(Goal p_goal) const;

    // -------------------------------------------------------------------------
    //! A person tells something: the robot believes it (@ref Beliefs::learn)
    //! and revises what it contradicts (@ref PlanningDomain::ask). The plan in
    //! progress is made again when the fact is new and is about one of its
    //! objects; a goal that waited for this answer starts
    //! again. Any other fact changes nothing to what the robot does. The first
    //! fact starts the mission, as the first goal does.
    //! @param p_fact What was said, its arguments as entity ids.
    //! @throws std::runtime_error what @ref start refuses.
    // -------------------------------------------------------------------------
    void learn(ToldFact p_fact);

    // -------------------------------------------------------------------------
    //! Stops ticking the controller (behavior tree, plan); the robots,
    //! sensors and scenario logic go on. Called when a run is judged over.
    //! Undone by @ref reset.
    // -------------------------------------------------------------------------
    void stopController()
    {
        m_controller_stopped = true;
    }

    // -------------------------------------------------------------------------
    //! A person said stop: every skill in progress is cancelled, the goals are
    //! dropped, and the robot stays where it is until the next one. A behavior
    //! tree or a GRAFCET waits for @ref resume. It holds from the next step,
    //! whatever the decision period, and also for a skill that a program asked
    //! for. A skill has the time to end well (@ref Skill::stopping); one that
    //! must never stop has @ref SkillSpec::cancellable false. The robots, the
    //! sensors and the dialog go on. This is not a safety function: a robot
    //! needs an emergency stop that cuts the power without this code.
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Leaves the method in progress and cancels its skills, until
    //! @ref resume. The goals stay, and the time of the pause does not count in
    //! the timeout of a recipe.
    // -------------------------------------------------------------------------
    void pause();

    // -------------------------------------------------------------------------
    //! Ends a pause: a tree starts again from its root, a plan is made again
    //! from the beliefs of now, a GRAFCET goes on from its step. No effect
    //! without a pause.
    // -------------------------------------------------------------------------
    void resume();

    // -------------------------------------------------------------------------
    //! Operator mode: the robots and sensors keep running, the behavior
    //! tree, the scheduler, the scenario logic and the assertions do not.
    //! Joint commands then come from the teach pendant.
    //! @param p_on True to suspend, false to resume.
    // -------------------------------------------------------------------------
    void suspend(bool p_on)
    {
        m_suspended = p_on;
    }

    // --- 2. Build: what the robots can do, see and say --------------------------

    //! @return The scheduler of every skill of the cell.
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
    //! time, the cell.
    //! @param p_id Robot id; empty for the only robot of the cell.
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
    //! robot), the time, the robots (@c robots, read only) and the devices of
    //! the cell; it names no robot.
    //! @return The context of the cell, valid as long as the mission.
    // -------------------------------------------------------------------------
    [[nodiscard]] CellContext const& cellContext() const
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
    //! The conversation with the people (section @c dialog: of the scenario):
    //! bind its C++ tools before @ref start (in @c ScenarioLogic::setup).
    //! @throws std::logic_error when the mission has no dialog.
    // -------------------------------------------------------------------------
    [[nodiscard]] MissionDialog& dialog();

    //! @return The conversation, or null without @c dialog: section.
    [[nodiscard]] MissionDialog const* findDialog() const
    {
        return m_dialog.get();
    }

    // -------------------------------------------------------------------------
    //! @return Where a program tells how to read a predicate, which goals and
    //!   facts a person may name, and which skills run an action
    //!   (@ref PlanningDomain). Fill it before @ref start.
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

    // -------------------------------------------------------------------------
    //! The beliefs shared by the robots: where they think the objects are.
    //! The perception writes them from the sensors (in a simulation, also
    //! the truth for a @c truth or @c noisy_truth prop); skills and
    //! observers read them through @ref RobotContext.
    //!
    //! @code
    //! if (robotik::WorldObject const* cube = mission.beliefs().find("red_cube"))
    //!     double const believed_x = cube->position.x;
    //! @endcode
    //!
    //! @return The beliefs.
    // -------------------------------------------------------------------------
    [[nodiscard]] Beliefs& beliefs()
    {
        return m_beliefs;
    }

    //! @copydoc beliefs()
    [[nodiscard]] Beliefs const& beliefs() const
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

    // -------------------------------------------------------------------------
    //! @return What the robot believes, as facts of the PDDL domain; null
    //!   without a domain, or before @ref start.
    // -------------------------------------------------------------------------
    [[nodiscard]] Knowledge const* knowledge() const
    {
        return m_knowledge.get();
    }

    // --- 3. Watch: what a host, a report or a test reads ------------------------

    //! @return The goals, the plan, the tries... of now.
    [[nodiscard]] Diagnostics diagnostics() const;

    //! Drops the current plan and plans again at the next decision (a button
    //! of an operator). No effect without a plan.
    //! @param p_cause Why, kept in the history of the planner.
    void replan(std::string p_cause);

    //! @return The GRAFCET in progress, for the buttons of an operator
    //!   (@ref GrafcetController::pulse), or null.
    [[nodiscard]] GrafcetController* grafcet();

    // -------------------------------------------------------------------------
    //! Asks a query of the mission from C++, without writing text.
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
    [[nodiscard]] virtual std::optional<double>
    requireQuery(std::string_view p_name,
                 std::vector<std::string> const& p_args) const;

    //! @return @c time, @c controller.success, the motion and planner
    //!   counters (and, in a simulation, the plugin metrics), measured now.
    [[nodiscard]] Metrics metrics() const
    {
        Metrics table;
        measure(table);
        return table;
    }

    // -------------------------------------------------------------------------
    //! Fills a table with the metrics of @ref metrics. A caller that measures
    //! at each step keeps the table: its strings are reused (Metrics.hpp).
    //! @param p_metrics Table to fill; its values are cleared first.
    // -------------------------------------------------------------------------
    virtual void measure(Metrics& p_metrics) const;

    // -------------------------------------------------------------------------
    //! The words a condition may use now: to read a condition once, then
    //! evaluate it at each step on @ref metrics. For a one-off question
    //! from a host, use @c Simulation::evaluate.
    //!
    //! @code
    //! robotik::Condition const placed = robotik::require(
    //!     robotik::compileCondition("(skill_succeeded Pick)", mission.vocabulary()));
    //! bool const holds = robotik::evaluate(placed, mission.metrics()).holds;
    //! @endcode
    //!
    //! @return The metrics published now and every query, for
    //!   @ref compileCondition.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual ConditionVocabulary vocabulary() const;

    //! @return The robots of the mission (the cell, in a simulation).
    [[nodiscard]] RoboticCell& cell()
    {
        return m_cell;
    }

    //! @copydoc cell()
    [[nodiscard]] RoboticCell const& cell() const
    {
        return m_cell;
    }

    //! @return What the robots were asked to do.
    [[nodiscard]] MissionSpec const& spec() const
    {
        return m_spec;
    }

    //! @return What the planner and the dialog may name.
    [[nodiscard]] std::span<PlanningEntity const> entities() const
    {
        return m_entities;
    }

    //! @return Seed of the current episode.
    [[nodiscard]] Seed seed() const
    {
        return m_seed;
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

protected:

    //! Build a mission that owns its cell. The cell outlives the scheduler
    //! and the device references held by skills, even during unwinding.
    Mission(std::unique_ptr<RoboticCell> p_cell,
            MissionSpec p_spec,
            std::vector<PlanningEntity> p_entities,
            std::string p_cell_id);

    // --- What a simulation adds around the decision --------------------------

    // -------------------------------------------------------------------------
    //! Before the controller decides: a simulation injects its faults.
    //! @param p_now Clock of the cell.
    //! @param p_elapsed Time since the last decision.
    // -------------------------------------------------------------------------
    virtual void beforeDecide(Seconds /*p_now*/, Seconds /*p_elapsed*/)
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! After the cell moved, also in operator mode: a simulation copies the
    //! truth into the beliefs (perception fidelity).
    // -------------------------------------------------------------------------
    virtual void afterMove()
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! Before the dialog reads the microphones: a simulation plays its
    //! story, and its microphones hear the sentences said.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    virtual void beforeListen(Seconds /*p_dt*/)
    {
        // Nothing on real robots: a driver feeds the microphones.
    }

    // -------------------------------------------------------------------------
    //! At the end of a step: a simulation runs its scenario logic.
    //! @param p_dt Duration asked for the step.
    //! @param p_measured Duration of the step on the clock of the cell.
    // -------------------------------------------------------------------------
    virtual void afterStep(Seconds /*p_dt*/, Seconds /*p_measured*/)
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! At the end of @ref start, before the first reset: a simulation
    //! builds its story, which names the metrics of the mission.
    // -------------------------------------------------------------------------
    virtual void started()
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! Puts the robots back at the start of an episode (@ref reset). A
    //! simulation also places the objects with the seed.
    //! @param p_seed Seed of the episode.
    // -------------------------------------------------------------------------
    virtual void resetRobots(Seed p_seed);

    // -------------------------------------------------------------------------
    //! Gives the time of the tick to the cell context and to each robot
    //! context.
    //! @param p_time Clock of the cell at the tick.
    //! @param p_dt Time since the last tick.
    // -------------------------------------------------------------------------
    void setTime(Seconds p_time, Seconds p_dt);

    //! Sets the status of the mission (a scenario logic without
    //! controller ends the run).
    void setStatus(Status p_status)
    {
        m_status = p_status;
    }

    //! @return The context of each robot, in the order of the cell.
    [[nodiscard]] std::span<RobotContext> contexts()
    {
        return m_contexts;
    }

    //! @return True when the mission decides (goals, tree, GRAFCET, dialog):
    //!   the scenario logic then never ends the run.
    [[nodiscard]] bool hasController() const;

    //! Keeps the jumps of the beliefs within a gate (see
    //! @ref Beliefs::setGate); true by default. Call it before @ref start.
    void useBeliefGate(bool p_on)
    {
        m_gate = p_on;
    }

    //! @return The queries of the mission: skills, beliefs, inputs.
    [[nodiscard]] std::vector<ConditionQuery> const& queries() const
    {
        return m_queries;
    }

private:

    //! How far @ref start went.
    enum class Start : std::uint8_t
    {
        No,     //!< Not called.
        Failed, //!< It threw, or it is in progress.
        Done,   //!< The mission may run.
    };

    //! Clock of the behavior trees: the clock of the cell, as the time point
    //! BlackThorn reads.
    [[nodiscard]] TreeClock treeClock() const;
    //! Checks a goal that a person or a program reads or asks for now.
    [[nodiscard]] Result<Goal> complete(std::string_view p_where,
                                        Goal p_goal) const;
    //! One decision: the goals, the tree or the GRAFCET.
    void decide();

    //! The robots, their devices and their clock.
    std::unique_ptr<RoboticCell> m_owned_cell;
    RoboticCell& m_cell;
    //! What the robots were asked to do.
    MissionSpec m_spec;
    //! What the planner and the dialog may name.
    std::vector<PlanningEntity> m_entities;
    //! @ref CellContext::id.
    std::string m_cell_id;
    //! @ref CellContext::robots: every robot of the cell.
    std::vector<Robot const*> m_robots;
    //! Beliefs shared by the robots.
    Beliefs m_beliefs;
    //! What the planner, the tree conditions and the cell skills read.
    CellContext m_cell_context{ m_beliefs };
    //! From the pictures of the cameras to the beliefs.
    std::unique_ptr<CameraFeed> m_cameras;
    //! Detectors run on every camera frame.
    PerceptionPipeline m_perception;
    //! Scheduler of every skill.
    std::unique_ptr<SkillScheduler> m_scheduler;
    //! One per robot, in the order of the robots of the cell.
    std::vector<RobotContext> m_contexts;
    //! Factory of the behavior tree nodes.
    std::unique_ptr<bt::NodeFactory> m_factory;
    //! Last controller status.
    Status m_status = Status::IDLE;
    //! See @ref start.
    Start m_start = Start::No;
    //! Gate the jumps of the beliefs (see @ref useBeliefGate).
    bool m_gate = true;
    //! The controller is no longer ticked.
    bool m_controller_stopped = false;
    //! The decision side was ticked since the last reset.
    bool m_ticked = false;
    //! Clock at the last tick of the decision side.
    Seconds m_last_tick{};
    //! Clock at the last decision.
    Seconds m_last_decision{};
    //! See @ref Diagnostics::stalled_steps.
    std::uint64_t m_stalled_steps = 0U;
    //! Queries of the mission.
    std::vector<ConditionQuery> m_queries;
    //! Seed of the episode.
    Seed m_seed;
    //! Teach pendant owns the joints; the scenario logic is frozen.
    bool m_suspended = false;
    //! Observers and bindings given by the program.
    PlanningDomain m_planning;
    //! What the robot believes, as facts; null without a domain. Everything
    //! below reads it.
    std::unique_ptr<Knowledge> m_knowledge;
    //! What drives the robots now: a tree, a plan or a GRAFCET. After the
    //! factory, the scheduler and the knowledge it uses.
    std::unique_ptr<MethodRunner> m_runner;
    //! The conversation with the people; null without @c dialog: section.
    std::unique_ptr<MissionDialog> m_dialog;
    //! Chooses the goals and the methods; null when a tree or a GRAFCET drives
    //! the robots, or without a domain.
    std::unique_ptr<Supervisor> m_supervisor;
};

// ----------------------------------------------------------------------------
//! Frame of the beliefs in the world, as the robot believes it: the
//! estimated base of the robot when it is alone, the world itself when the
//! robots share the beliefs or the scenario writes @c perception.frame:
//! @c world. A host draws a belief with
//! @c beliefFrame(mission) * belief; a skill uses @ref toBase instead.
//! @param p_mission The mission.
//! @return The frame of @c Mission::beliefs in the world.
// ----------------------------------------------------------------------------
[[nodiscard]] Pose beliefFrame(Mission const& p_mission);

} // namespace robotik
