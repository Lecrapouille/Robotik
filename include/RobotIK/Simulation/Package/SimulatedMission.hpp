// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedMission.hpp
//! Runs a job in a simulated work area: the job of the robots
//! (@ref robotik::Mission) in a cell with physics and truth, with the
//! people of a story, the faults of the scenario and a scenario logic.
//!
//! A C++ program builds one from a @ref robotik::CellDesc and a
//! @ref robotik::SimulatedMissionSpec (or calls
//! @ref robotik::StandaloneMission::open); @c Simulation builds one from a
//! scenario file. Headless: a 3D view attaches to the feed of its cell
//! (@ref robotik::RoboticCell::getFeed) when a program wants to watch.
//!
//! @par Contract
//! - Promises: same descriptions and same seed, same run. The beliefs
//!   (@ref robotik::Mission::getBeliefs) are kept apart from the truth, which
//!   is read on the cell (@ref robotik::SimulatedMission::cell): the skills,
//!   the planner and the @ref robotik::Mission are compiled without the
//!   Cell layer (@c make @c check-layers).
//! - Expects: one @ref robotik::Mission::step per control period.
//! - Errors: descriptions that cannot be built throw @c std::runtime_error
//!   in the constructor (@ref robotik::StandaloneMission::open turns it into
//!   a @c Result); a name written in C++ that the world does not have throws
//!   @c std::invalid_argument (methods that start with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Cell/RoboticCell.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Simulation/Faults/Faults.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/SimulatedMissionSpec.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <cstddef>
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

// ****************************************************************************
//! The cell and the description of a simulated mission. They must exist
//! before the @ref Mission that runs on the cell: a @ref SimulatedMission
//! derives from this class first (the C++ idiom "base from member").
// ****************************************************************************
class SimulatedMissionCell
{
protected:

    // -------------------------------------------------------------------------
    //! Checks the description, then builds the cell.
    //! @throws std::runtime_error when a description breaks a rule of
    //!   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    SimulatedMissionCell(compages::world::World& p_world,
                         CellDesc p_desc,
                         SimulatedMissionSpec p_spec);

    //! The robots, the objects, the physics and the truth.
    RoboticCell m_cell;
    //! The description of the run, simulation fields included.
    SimulatedMissionSpec m_simulated;
};

// ****************************************************************************
//! Robots of a simulated cell doing a job together, replayable from a seed.
//!
//! Why: the @ref Mission decides on any team of robots and never reads the
//! truth. A simulation adds what only it has: the physics and the truth of
//! the cell, the people of the story, the faults it injects, the beliefs it
//! may copy from the truth (perception fidelity) and the C++ of the
//! scenario (@ref ScenarioLogic). This class adds them around the mission,
//! as @ref RoboticCell adds the physics around a @ref RobotTeam.
//!
//! When: a program runs a job in the simulator, with or without files. A
//! test or an application builds it from a @ref CellDesc and a
//! @ref SimulatedMissionSpec (@ref StandaloneMission::open); the
//! @c Simulation of the Package layer builds it from a scenario file.
//!
//! How: a step of the @ref Mission, with these additions:
//! - before the decision, apply the faults;
//! - after the team moved, update object estimates that use @c truth or
//!   @c noisy_truth sources;
//! - before the dialog, advance the story: the microphones hear the
//!   sentences said in their range;
//! - at the end, call the scenario logic @c act, @c simulate and
//!   @c observe.
//!
//! @ref cell exposes actual positions; a skill receives only its
//! @ref RobotContext. The report identifies a simulated source of beliefs;
//! see @ref PerceptionSpec and @ref perceptionSummary.
//!
//! From tests/Examples/TestLayerExamples.cpp (TaskRunsOneSkill):
//! @code
//! robotik::StandaloneMission opened =
//!     robotik::require(robotik::StandaloneMission::open(std::move(desc)));
//! robotik::SimulatedMission& mission = opened.mission();
//! auto const raise = mission.skills().add<robotik::MoveJointSkill>(
//!     { .name = "Raise" }, "joint2", robotik::Radians(0.5));
//! mission.run(raise, robotik::Seconds(10.0));         // SkillState::Succeeded
//! mission.cell().requirePose("cube").position.x;      // truth, for a measure
//! @endcode
// ****************************************************************************
class SimulatedMission final: private SimulatedMissionCell, public Mission
{
public:

    // -------------------------------------------------------------------------
    //! Builds the cell and the mission; calls @ref ScenarioLogic::setup,
    //! then builds the physics of the cell, then starts the mission
    //! (@ref Mission::start) and resets with the seed of the mission.
    //! @param p_world ECS world receiving the entities; it must outlive the
    //!   mission.
    //! @param p_desc What exists: robots, objects, physics fidelity.
    //! @param p_spec What the robots must do, and what the simulation adds
    //!   (faults, story, parameters).
    //! @param p_logic Scenario logic (skills, detectors, metrics); not owned,
    //!   it must outlive the mission.
    //! @throws std::runtime_error when a description breaks a rule of
    //!   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    SimulatedMission(compages::world::World& p_world,
                     CellDesc p_desc,
                     SimulatedMissionSpec p_spec,
                     ScenarioLogic* p_logic = nullptr);
    ~SimulatedMission() override;

    // -------------------------------------------------------------------------
    //! Says whether each camera that waits for simulated pictures has a
    //! source: a scenario that reads pictures (@c perception: sensed) needs
    //! a 3D view attached to the feed of the cell before its first step,
    //! and until the end of the run. Each step calls it and throws its
    //! error: a view that goes during the run stops it, it does not leave
    //! it blind. A host calls it after it attached its view, to report a
    //! load error.
    //! @return The error that names the cameras without pictures.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> checkPictures() const;

    // -------------------------------------------------------------------------
    //! Starts a new episode: the cell, the beliefs, the skills, the faults,
    //! the story and the controller start again.
    //! @param p_seed Derives the prop layout ("world"), the faults
    //!   ("faults") and the sensor noise (one stream per sensor name).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed) override;
    using Mission::reset;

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
    //! @ref RoboticCell::addQuery; the story is built just after it, and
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
                 std::vector<std::string> const& p_args) const override;

    //! @return The metrics of the @ref Mission, the plugin metrics and those
    //!   of an external simulator, measured now.
    void measure(Metrics& p_metrics) const override;

    //! @return The words of @ref Mission::vocabulary, the queries of the
    //!   cell, of the story and of an external simulator.
    [[nodiscard]] ConditionVocabulary vocabulary() const override;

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
    [[nodiscard]] ConfigNode const& getParameters() const
    {
        return m_simulated.parameters;
    }

    //! @return What the simulation adds to the job: faults, story,
    //!   parameters. The @ref MissionSpec part is @ref Mission::getSpec.
    [[nodiscard]] SimulatedMissionSpec const& getSimulatedSpec() const
    {
        return m_simulated;
    }

protected:

    //! Applies the faults due now.
    void beforeDecide(Seconds p_now, Seconds p_elapsed) override;
    //! Copies the truth into the beliefs of the @c truth and
    //! @c noisy_truth props.
    void afterMove() override;
    //! Plays the story: robot speakers to the story, actors, microphones.
    void beforeListen(Seconds p_dt) override;
    //! Runs the scenario logic: @c act, @c simulate, @c observe, status.
    void afterStep(Seconds p_dt, Seconds p_measured) override;
    //! Builds the story, which names the metrics of the controller.
    void started() override;
    //! Puts the cell back, the objects placed with the seed.
    void resetRobots(Seed p_seed) override;

private:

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
};

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @param p_id Entity id.
//! @return Where the beliefs about prop or actor @p p_id come from
//!   (sensed, truth, noisy_truth); @c Sensed for other entities.
// ----------------------------------------------------------------------------
[[nodiscard]] PerceptionFidelity perceptionOf(SimulatedMission const& p_mission,
                                              std::string_view p_id);

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @return True when the simulator feeds the beliefs of a prop or more
//!   (see @ref PerceptionFidelity): written in the run report.
// ----------------------------------------------------------------------------
[[nodiscard]] bool hasPerceptionMock(SimulatedMission const& p_mission);

// ----------------------------------------------------------------------------
//! @param p_mission The mission.
//! @return The perception level of most props, then the exceptions, e.g.
//!   "truth, red_cube: sensed", for reports.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string perceptionSummary(SimulatedMission const& p_mission);

} // namespace robotik
