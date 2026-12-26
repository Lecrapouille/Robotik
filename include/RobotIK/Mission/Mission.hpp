// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Mission.hpp
//! Runs a job with a team of robots: it chooses the skills, shares the
//! devices, updates what the robots believe and talks with the people. It
//! works the same on real robots and in the simulator.
//!
//! The team is what moves (@ref robotik::RobotTeam: robots, devices,
//! clock); the mission is what the robots do. On real robots a program
//! builds one on its team; in the simulator the Package layer builds a
//! @c SimulatedMission, which adds the cell (physics, truth), the story of
//! the people and the faults around this class.
//!
//! @par Contract
//! - Promises: the mission reads no truth: its beliefs come from the
//!   cameras (@ref robotik::Mission::perception) and from what the skills
//!   write; it is compiled without the Cell, Sim and Backends layers
//!   (@c make @c check-layers) and links with librobotik-core.
//! - Expects: the skills are added, then @ref robotik::Mission::start is
//!   called once (the first @ref robotik::Mission::step calls it), then one
//!   @ref robotik::Mission::step per control period.
//! - Errors: descriptions that cannot be built (a behavior tree, a GRAFCET,
//!   a domain) throw @c std::runtime_error in @ref robotik::Mission::start;
//!   a name written in C++ that the team does not have throws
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
#include "RobotIK/Robot/RobotTeam.hpp"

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

class MissionDialog;
class PlanningEngine;
class Supervisor;

// ****************************************************************************
//! Robots of a team doing a job together, replayable from a seed.
//!
//! Why: the decision of a job (which skill now, what the robots believe,
//! what a person asked) is the same on real robots and in the simulator.
//! This class holds it, on a @ref RobotTeam: it never reads the truth, it
//! needs no physics and no ECS world.
//!
//! When: a program runs a job on real robots (its team has the drivers),
//! or a test runs one on robots without physics. In the simulator, use
//! @c SimulatedMission (Package layer), which derives from this class.
//!
//! How: each step performs these operations in order:
//! - before the decision, the simulation may inject its faults;
//! - update the controller (behavior tree, planner or GRAFCET), which
//!   requests skills;
//! - start eligible skills and update running skills;
//! - step the team: commands out, physics (in a simulation), measures in,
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
//! From tests/Mission/TestMissionWithoutSimulation.cpp:
//! @code
//! robotik::RobotTeam team;
//! team.addRobot("arm", urdf).connect(std::move(driver)); // a real driver
//! robotik::Mission mission(team, spec);
//! auto const raise = mission.skills().add<robotik::MoveJointSkill>(
//!     { .name = "Raise" }, "revolute_joint", robotik::Radians(0.5));
//! mission.start();
//! mission.run(raise, robotik::Seconds(10.0));         // SkillState::Succeeded
//! @endcode
// ****************************************************************************
class Mission: private compages::NotCopiable
{
    // The policy of a role: it chooses which controller the mission runs.
    friend class Supervisor;

public:

    // -------------------------------------------------------------------------
    //! Builds the beliefs, the scheduler and the dialog on a team. Add the
    //! skills, the detectors and the planner bindings, then call
    //! @ref start.
    //! @param p_team The robots; it must outlive the mission. Its robots and
    //!   devices are added: the mission adds none.
    //! @param p_spec What the robots must do: controller, beliefs, dialog.
    //! @param p_entities What the planner and the dialog may name: objects,
    //!   places, people, with their kind and their words.
    //! @param p_cell_id Name of the work area (@ref CellContext::id).
    //! @throws std::invalid_argument when the decision period is negative or
    //!   not finite.
    // -------------------------------------------------------------------------
    Mission(RobotTeam& p_team,
            MissionSpec p_spec,
            std::vector<PlanningEntity> p_entities = {},
            std::string p_cell_id = {});
    virtual ~Mission();

    // --- Running -------------------------------------------------------------

    // -------------------------------------------------------------------------
    //! Activates the robots, adds the skills @c Home and @c Stop, builds the
    //! controller (behavior tree, planner, GRAFCET), starts the dialog, then
    //! resets with the seed of the mission. Does nothing the second time.
    //! @throws std::runtime_error when the controller cannot be built.
    // -------------------------------------------------------------------------
    void start();

    // -------------------------------------------------------------------------
    //! Advance the run by one step, in the order described above. @c
    //! RobotContext::dt is the time since the previous decision update. The
    //! first update uses @p p_dt. Decisions are not updated if the clock has
    //! not advanced; see @ref stalledSteps. With a decision period
    //! (@c MissionSpec::controller.decision_period), the decisions are
    //! updated once the period went by, and the robots move at each step in
    //! between. Calls @ref start first if it was not called.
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
    //!   fault, see @ref RobotTeam::getHealthStatus); a supervisor decides
    //!   what follows (stop, wait for the link, call an operator).
    //! @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt);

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
    //! @param p_limit Time allowed on the clock of the team, from now.
    //! @param p_dt Step.
    //! @return The final state, or @c Waiting / @c Running at the limit.
    // -------------------------------------------------------------------------
    SkillState
    run(SkillId p_skill, Seconds p_limit, Seconds p_dt = Seconds(0.01));

    // -------------------------------------------------------------------------
    //! Steps until the controller ends (behavior tree, plan, or the status of
    //! the scenario logic), or until the limit.
    //! @param p_limit Time allowed on the clock of the team, from now.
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
    //!
    //! The goal replaces the one in progress, whose skills are cancelled. In a
    //! mission with a role (@ref RoleSpec) use @ref getAgenda instead: a goal
    //! given here is dropped when the agenda starts its next one.
    // -------------------------------------------------------------------------
    void achieve(PlannerSpec p_spec);

    // -------------------------------------------------------------------------
    //! Gives a goal to a robot that has a role (@ref RoleSpec): the agenda
    //! does it when its turn comes, with a recipe or with the planner, and
    //! asks a person when something is missing. The program does not wait.
    //!
    //! @code
    //! robotik::GoalId const box =
    //!     mission.submit("(in red_cube box)").take();
    //! while (!robotik::isOver(*mission.getGoalState(box)))
    //!     mission.step(dt);
    //! @endcode
    //!
    //! @param p_goal Literals to reach together, in PDDL.
    //! @param p_speaker Who asked, told the result; empty: the program.
    //! @return The number of the goal, or why it cannot be one: no role, a
    //!   literal that does not fit the domain, too many goals that wait.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<GoalId> submit(std::vector<Literal> p_goal,
                                        std::string p_speaker = {});

    //! Same, for one literal as a scenario writes it.
    [[nodiscard]] Result<GoalId> submit(std::string_view p_goal);

    // -------------------------------------------------------------------------
    //! Drops a goal: its skills end at the next decision, the other goals
    //! stay.
    //! @return False when it is over already, or unknown.
    // -------------------------------------------------------------------------
    bool cancel(GoalId p_goal);

    // -------------------------------------------------------------------------
    //! @return Where a goal is, or nothing (@ref Agenda::getState).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<GoalState> getGoalState(GoalId p_goal) const;

    // -------------------------------------------------------------------------
    //! @return What the robot believes, as facts of the PDDL domain; null
    //!   without a planner. With a role it is there from the start.
    // -------------------------------------------------------------------------
    [[nodiscard]] Knowledge const* getKnowledge() const;

    // -------------------------------------------------------------------------
    //! @param p_literal A literal, @c "(tidy red_brick)".
    //! @return Whether the robot believes it now; why the literal cannot be
    //!   read (unknown predicate, no planner).
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Truth> evaluate(std::string_view p_literal) const;

    // -------------------------------------------------------------------------
    //! A person tells something: the robot believes it (@ref Beliefs::learn)
    //! and revises what it contradicts (@ref PlanningDomain::ask). With a
    //! role, the goal in progress, or the one that waited for this answer, is
    //! planned again.
    //! @param p_fact What was said, its arguments as entity ids.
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
    //! A person said stop: the tree, the plan or the GRAFCET in progress is
    //! left and its skills are cancelled; the robots, the sensors and the
    //! dialog go on. Without this, a tree asks for its skills again at its
    //! next tick. The next request of a person starts a tree again; a plan
    //! asked by a person is dropped; a GRAFCET waits for
    //! @ref resumeController. A robot with a role stops through its agenda
    //! instead.
    // -------------------------------------------------------------------------
    void pauseController();

    // -------------------------------------------------------------------------
    //! Ends a pause: a tree starts again from its root, a plan of
    //! the scenario is made again from the beliefs of now, a GRAFCET goes on
    //! from its step. No effect
    //! without a pause.
    // -------------------------------------------------------------------------
    void resumeController()
    {
        m_paused = false;
    }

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

    // --- The decision side ---------------------------------------------------

    //! @return The scheduler of every skill of the team.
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
    //! @param p_id Robot id; empty for the only robot of the team.
    //! @return Context of the robot.
    //! @throws std::invalid_argument if there is no such robot.
    //! @throws std::logic_error for an empty @p p_id in a team with several
    //!   robots: there is no implicit robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotContext& requireContext(std::string_view p_id = {});

    // -------------------------------------------------------------------------
    //! What decides for the whole team reads: the planner, the conditions of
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
    //! @return What the robots have to do, or null without a role
    //!   (@ref MissionSpec::role).
    // -------------------------------------------------------------------------
    [[nodiscard]] Agenda* getAgenda();

    //! @copydoc getAgenda()
    [[nodiscard]] Agenda const* getAgenda() const;

    // -------------------------------------------------------------------------
    //! @return Each try to reach a goal of the role since the reset: which
    //!   recipe or plan, and how it ended. Empty without a role. Include
    //!   @c RobotIK/Mission/Agenda.hpp to read them.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<Attempt const> getAttempts() const;

    // -------------------------------------------------------------------------
    //! @return Observers and bindings of the PDDL planner. Fill them before
    //!   @ref start; they are used when the controller is a @c planner (see
    //!   @ref PlanningDomain).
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

    //! @return The planner controller, or null when the mission has none.
    [[nodiscard]] PlanExecutor* planner()
    {
        return m_executor.get();
    }

    //! @return The planner controller, read only (reports, panels).
    [[nodiscard]] PlanExecutor const* planner() const
    {
        return m_executor.get();
    }

    //! @return The GRAFCET controller, or null when the mission has none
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

    //! @return Controller status (behavior tree, planner, or scenario logic
    //!   without one); @c IDLE before the first tick.
    [[nodiscard]] Status status() const
    {
        return m_status;
    }

    // --- Beliefs: what the robots know ---------------------------------------

    // -------------------------------------------------------------------------
    //! The beliefs shared by the robots: where they think the objects are.
    //! The perception writes them from the sensors (in a simulation, also
    //! the truth for a @c truth or @c noisy_truth prop); skills and
    //! observers read them through @ref RobotContext.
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

    // --- Measures: metrics, conditions, queries ------------------------------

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

    // --- Getters -------------------------------------------------------------

    //! @return The robots of the mission (the cell, in a simulation).
    [[nodiscard]] RobotTeam& team()
    {
        return m_team;
    }

    //! @copydoc team()
    [[nodiscard]] RobotTeam const& team() const
    {
        return m_team;
    }

    //! @return What the robots were asked to do.
    [[nodiscard]] MissionSpec const& getSpec() const
    {
        return m_spec;
    }

    //! @return What the planner and the dialog may name.
    [[nodiscard]] std::span<PlanningEntity const> getEntities() const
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

    //! @return True once @ref start was called.
    [[nodiscard]] bool isStarted() const
    {
        return m_started;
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

protected:

    // --- What a simulation adds around the decision --------------------------

    // -------------------------------------------------------------------------
    //! Before the controller decides: a simulation injects its faults.
    //! @param p_now Clock of the team.
    //! @param p_elapsed Time since the last decision.
    // -------------------------------------------------------------------------
    virtual void beforeDecide(Seconds /*p_now*/, Seconds /*p_elapsed*/)
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! After the team moved, also in operator mode: a simulation copies the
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
    //! @param p_measured Duration of the step on the clock of the team.
    // -------------------------------------------------------------------------
    virtual void afterStep(Seconds /*p_dt*/, Seconds /*p_measured*/)
    {
        // Nothing on real robots.
    }

    // -------------------------------------------------------------------------
    //! At the end of @ref start, before the first reset: a simulation
    //! builds its story, which names the metrics of the controller.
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
    //! @param p_time Clock of the team at the tick.
    //! @param p_dt Time since the last tick.
    // -------------------------------------------------------------------------
    void setTime(Seconds p_time, Seconds p_dt);

    //! Sets the status of the mission (a scenario logic without
    //! controller ends the run).
    void setStatus(Status p_status)
    {
        m_status = p_status;
    }

    //! @return The context of each robot, in the order of the team.
    [[nodiscard]] std::span<RobotContext> getContexts()
    {
        return m_contexts;
    }

    //! @return True when a controller decides (tree, planner, GRAFCET,
    //!   dialog): the scenario logic then never ends the run.
    [[nodiscard]] bool hasController() const;

    //! Keeps the jumps of the beliefs within a gate (see
    //! @ref Beliefs::setGate); true by default. Call it before @ref start.
    void useBeliefGate(bool p_on)
    {
        m_gate = p_on;
    }

    //! @return The queries of the mission: skills, beliefs, inputs.
    [[nodiscard]] std::vector<ConditionQuery> const& getQueries() const
    {
        return m_queries;
    }

private:

    //! Feeds the beliefs from the camera frames of every robot.
    void connectPerception();
    //! Gives the pictures taken during the move of the step to the
    //! perception, and its detections to the beliefs.
    void perceive();
    //! Adds the generic skills (@c Home, @c Stop...) to the scheduler.
    void addSkills();
    //! Builds the behavior tree of the mission, if it has one.
    void loadTree();

    // --- What the supervisor of a role runs ----------------------------------

    //! Makes a planner controller for a goal.
    [[nodiscard]] std::unique_ptr<PlanExecutor>
    makeExecutor(PlannerSpec const& p_spec);
    //! Builds a behavior tree.
    //! @param p_arguments Values of its keys (@c ${object}).
    //! @param p_strict Refuses an argument that the file never names.
    //! @throws std::runtime_error when the file is wrong.
    [[nodiscard]] std::unique_ptr<bt::Tree>
    makeTree(std::filesystem::path const& p_file,
             std::map<std::string, std::string, std::less<>> const& p_arguments,
             bool p_strict = false);
    //! Loads a GRAFCET.
    //! @throws std::runtime_error when the file is wrong.
    [[nodiscard]] std::unique_ptr<GrafcetController>
    makeGrafcet(GrafcetSpec const& p_spec);
    //! @return True when a plan, a tree or a GRAFCET drives the robots.
    [[nodiscard]] bool hasRunner() const;
    //! One tick of what drives the robots.
    [[nodiscard]] Status tickController();
    //! Stops what drives the robots and cancels its skills.
    void dropController();

    //! Clock of the behavior trees and of the planner: the clock of the
    //! team, as the time point BlackThorn reads.
    [[nodiscard]] TreeClock treeClock() const;
    //! The queries of the mission: skills, beliefs and inputs.
    [[nodiscard]] std::vector<ConditionQuery> missionQueries() const;

    //! The robots, their devices and their clock.
    RobotTeam& m_team;
    //! What the robots were asked to do.
    MissionSpec m_spec;
    //! What the planner and the dialog may name.
    std::vector<PlanningEntity> m_entities;
    //! @ref CellContext::id.
    std::string m_cell_id;
    //! @ref CellContext::team: every robot of the team.
    std::vector<Robot const*> m_robots;
    //! Beliefs shared by the robots.
    Beliefs m_beliefs;
    //! What the planner, the tree conditions and the cell skills read.
    CellContext m_cell_context{ m_beliefs };
    //! Camera of the last frame given to the perception, or null.
    Camera const* m_detection_camera = nullptr;
    //! A camera that took a picture during the move of the step, and the
    //! robot (or the cell) that carries it.
    struct TakenPicture
    {
        Camera* camera;
        RobotRuntime* carrier;
    };
    //! The pictures taken during the move, given to the perception after it
    //! (@ref perceive): the detectors never run inside the step of the
    //! robots. One place per camera, reserved by @ref connectPerception.
    std::vector<TakenPicture> m_taken;
    //! Detectors run on every camera frame.
    PerceptionPipeline m_perception;
    //! Scheduler of every skill.
    std::unique_ptr<SkillScheduler> m_scheduler;
    //! One per robot, in the order of the robots of the team.
    std::vector<RobotContext> m_contexts;
    //! Factory of the behavior tree nodes.
    std::unique_ptr<bt::NodeFactory> m_factory;
    //! Behavior tree of the mission, or null.
    std::unique_ptr<bt::Tree> m_tree;
    //! Last controller status.
    Status m_status = Status::IDLE;
    //! @ref start was called.
    bool m_started = false;
    //! Gate the jumps of the beliefs (see @ref useBeliefGate).
    bool m_gate = true;
    //! The controller is no longer ticked.
    bool m_controller_stopped = false;
    //! See @ref pauseController.
    bool m_paused = false;
    //! The decision side was ticked since the last reset.
    bool m_ticked = false;
    //! Clock at the last tick of the decision side.
    Seconds m_last_tick{};
    //! See @ref stalledSteps.
    std::uint64_t m_stalled_steps = 0U;
    //! Queries of the mission.
    std::vector<ConditionQuery> m_queries;
    //! Seed of the episode.
    Seed m_seed;
    //! Teach pendant owns the joints; the scenario logic is frozen.
    bool m_suspended = false;
    //! Observers and bindings given by the program.
    PlanningDomain m_planning;
    //! After the factory and the scheduler it uses.
    std::unique_ptr<PlanExecutor> m_executor;
    //! One planner for every goal of a domain: it keeps its thread and the
    //! domain it read.
    std::shared_ptr<PlanningEngine> m_engine;
    //! Domain file of @ref m_engine.
    std::filesystem::path m_engine_domain;
    //! Rules of the planner, read once and shared by its goals; or null.
    std::shared_ptr<RuleBook> m_rules;
    //! Files of @ref m_rules.
    std::vector<std::filesystem::path> m_rule_files;
    //! GRAFCET of the mission, or null. After the scheduler it uses.
    std::unique_ptr<GrafcetController> m_grafcet;
    //! The conversation with the people; null without @c dialog: section.
    std::unique_ptr<MissionDialog> m_dialog;
    //! Chooses the goals and the methods of a role; null without one.
    std::unique_ptr<Supervisor> m_supervisor;
};

// ----------------------------------------------------------------------------
//! Frame of the beliefs in the world, as the robot believes it: the
//! estimated base of the robot when it is alone, the world itself when the
//! robots share the beliefs or the scenario writes @c perception.frame:
//! @c world. A host draws a belief with
//! @c beliefFrame(mission) * belief; a skill uses @ref toBase instead.
//! @param p_mission The mission.
//! @return The frame of @c Mission::getBeliefs in the world.
// ----------------------------------------------------------------------------
[[nodiscard]] Pose beliefFrame(Mission const& p_mission);

} // namespace robotik
