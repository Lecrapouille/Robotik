// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionSpec.hpp
//! Describes the job for the robots: how they decide, their saved paths,
//! possible failures, information sources, story and other settings.
//!
//! Plain data next to a @ref robotik::CellDesc (what exists): a program
//! fills it in a few lines, or the Package layer reads it from a scenario
//! file.
//!
//! @par Contract
//! - Promises: plain data and free functions; nothing here reads a file.
//! - Expects: a robot named by a skill or a fault exists in the cell.
//! - Errors: @c validate returns a @c Result. The YAML readers and
//!   @c StandaloneMission::open call it, so a wrong description is a message,
//!   not an abort; building a @ref robotik::RoboticCell from it directly
//!   throws that message.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"
#include "RobotIK/Autonomy/Grafcet/GrafcetSpec.hpp"
#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"
#include "RobotIK/Cell/CellDesc.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/Faults.hpp"
#include "RobotIK/Mission/Story/StorySpec.hpp"
#include "RobotIK/Robot/Fidelity.hpp"
#include "RobotIK/Robot/Trajectory.hpp"

#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The value of one input of the scenario for this run.
//!
//! An input is what changes from one run of a scenario to the next (when
//! the visitor arrives, whether the host is here). The scenario file
//! declares it, the run chooses its value (`robotik-run --input`, an
//! experiment), and the conditions read it with @c (input x) or
//! @c (input x value) (doc/reference/scenario-file.md, Inputs).
// ****************************************************************************
struct InputValue
{
    //! As written: @c "name_host", @c "600", @c "true".
    std::string text;
    //! The number, or 1 and 0 for @c true and @c false; none for a text.
    std::optional<double> number;
    //! The values a @c one_of allows; empty for a range.
    std::vector<std::string> choices;
};

//! The inputs of a run, by name.
using InputValues = std::map<std::string, InputValue, std::less<>>;

// ----------------------------------------------------------------------------
//! The query @c input on these values: @c (input x) is the number of @c x,
//! @c (input x value) is 1 when @c x is @c value, else 0.
//!
//! @code
//! robotik::ConditionVocabulary vocabulary;
//! vocabulary.queries.push_back(robotik::inputQuery(inputs));
//! // (implies (input host_here true) (< (input arrival) 900))
//! @endcode
//! @param p_inputs The values; must outlive the query.
//! @return The query. It refuses at compile time an unknown input, a value
//!   that the @c one_of does not list, and @c (input x) on a text.
// ----------------------------------------------------------------------------
[[nodiscard]] ConditionQuery inputQuery(InputValues const& p_inputs);

// ****************************************************************************
//! The strategy driving the robot: a behavior tree, a planner goal, a
//! GRAFCET (see @ref GrafcetSpec), or none (the scenario logic drives it).
//! One of them at most.
//!
//! @code
//! controller:
//!   planner:
//!     domain: scenarios/pick_and_place.domain.pddl
//!     method: search                      # or pabt: reactive tree, no search
//!     facts:                              # block lists: a flow list [a(x, y)]
//!       - compatible(vacuum, cube)        # would split at the comma
//!     goal:
//!       - (in red_cube box)               # or goal_pddl: "(forall ...)"
//!     replan: { max: 3, delay: 0.5 }      # new plans (pabt: retries after a
//!                                         # failed action); simulated s before
//!     verify: true                        # check the effects on the beliefs
//!                                         # (observed: only fresh observations)
//!     parallel: true                      # independent steps run together
//!     search: lama                        # planner search preset
//!     timeout: 10                         # wall-clock safety net (s)
//! @endcode
//!
//! The objects of the problem are the world entities with a @c kind; the
//! state comes from the observers of the plugin (@ref PlanningDomain).
// ****************************************************************************
struct ControllerSpec
{
    //! Behavior tree file, or empty.
    std::filesystem::path behavior_tree;
    //! Planner goal, or nothing.
    std::optional<PlannerSpec> planner;
    //! GRAFCET of an industrial cell, or nothing.
    std::optional<GrafcetSpec> grafcet;
};

// ****************************************************************************
//! How the true position is degraded at the @c noisy_truth level.
//!
//! The @c truth level gives perfect beliefs, which no camera gives. This
//! adds what a detector does wrong: noise on the position, objects missed
//! at some steps, objects too far to be seen. The draws come from the seed,
//! so a run stays the same for the same seed. All zero (the default) is the
//! @c truth level.
// ****************************************************************************
struct TruthNoise
{
    //! Gaussian noise on each axis (m).
    Length sigma{ 0.0 };
    //! Chance that an object is not seen at a step, in [0, 1].
    double dropout = 0.0;
    //! Objects farther than this from every robot base are not seen (m).
    Length range{ std::numeric_limits<double>::infinity() };
};

// ****************************************************************************
//! Section @c perception: of a scenario (see @ref PerceptionFidelity).
//!
//! Choose the source of each object estimate. @c sensed uses camera detectors.
//! @c truth and @c noisy_truth generate estimates from the simulated world.
//! These sources let a skill test run without image recognition. A camera test
//! must use camera input. The report records the source used by each run.
// ****************************************************************************
struct PerceptionSpec
{
    //! Level of every object not in @ref overrides.
    PerceptionFidelity fidelity = PerceptionFidelity::Sensed;
    //! Level per world entity id.
    std::map<std::string, PerceptionFidelity, std::less<>> overrides;
    //! Level of the @c sensed objects when no camera has an image source (a
    //! headless run); @c Sensed keeps them unseen.
    PerceptionFidelity blind = PerceptionFidelity::Sensed;
    //! Degradation of the @c noisy_truth level.
    TruthNoise noise;
    //! A belief older than this is unknown to the planner; infinite by
    //! default.
    Seconds max_age{ std::numeric_limits<double>::infinity() };
};

// ----------------------------------------------------------------------------
//! @param p_perception Perception section.
//! @param p_id Entity id.
//! @param p_blind True when no camera has an image source.
//! @return The level of that entity.
// ----------------------------------------------------------------------------
[[nodiscard]] PerceptionFidelity fidelityOf(PerceptionSpec const& p_perception,
                                            std::string_view p_id,
                                            bool p_blind);

// ****************************************************************************
//! Section @c dialog: of a scenario: a person talks to the robot, a language
//! model chooses a tool and its arguments, the mission runs it.
//!
//! @code{.yaml}
//! dialog:
//!   system: You are a robot arm in a workshop. Answer in French.
//!   user:                              # what the person says, in turns
//!     - "Prends un cube et mets-le dans le bac."
//!     - "Le rouge."                    # said when the robot asks or is idle
//!   defaults: { in: { bin: box } }     # "the bin" is box: never asked
//!   model: local                       # data/llms/local.llm.yaml; none: the script
//!   script: scenarios/chat.dialog_script.yaml   # the scripted model (CI)
//! @endcode
//!
//! What the person may ask is decided in C++, never here: every skill with
//! a description (@ref SkillSpec::description), every predicate the logic
//! offers (@ref PlanningDomain::offer) and every tool it binds
//! (@ref MissionDialog::tools).
// ****************************************************************************
struct DialogSpec
{
    //! What the robot does when it is asked something while a goal runs.
    enum class OnBusy : std::uint8_t
    {
        Refuse,  //!< Says it is busy; the request is dropped.
        Replace, //!< Drops the goal in progress and takes the new one.
    };

    //! The robot that listens and speaks; empty: the only robot.
    std::string robot{};
    //! The language model: @c model: of the scenario, or the one the host
    //! chose (@c robotik-run @c --llm, the Model list of the Conversation panel); the script without.
    LlmSpec llm{};
    //! Replies of the scripted model.
    std::vector<ScriptedLanguageModel::Exchange> script{};
    //! Who the robot is, how and in which language it talks: the first
    //! words of the prompt; empty: a default.
    std::string system{};
    //! What a person says, in order, without a body or a story: the first
    //! sentence at the start, each next one when the robot asks a question
    //! or is idle. The run ends when the last one is done (@c DialogDone).
    std::vector<std::string> user{};
    //! Values never asked, by tool, then by argument: @c in (the goal
    //! @c achieve_in) or the name of a C++ tool.
    std::map<std::string, std::map<std::string, std::string, std::less<>>,
             std::less<>>
        defaults{};
    //! Says each step of a plan as it starts, and how a goal ends.
    bool narrate = false;
    //! A request while a goal runs.
    OnBusy on_busy = OnBusy::Refuse;
    //! What the robot says when it starts a request.
    std::string acknowledge = "OK.";
};

// ****************************************************************************
//! Section @c physics: of a scenario.
//!
//! @code{.yaml}
//! physics:
//!   fidelity: abstract        # abstract (default) | rigid | contact
//!   overrides:                # per world entity or actuator
//!     red_cube: rigid
//! @endcode
// ****************************************************************************
struct MissionSpec
{
    //! Name of the cell (a scenario id), used in reports and PDDL problems.
    std::string id;
    //! Master seed of the run; every random stream derives from it.
    std::uint64_t seed = 0;
    //! Behavior tree, planner goal, or neither.
    ControllerSpec controller;
    //! Paths the scenario logic can follow, by name.
    std::map<std::string, Trajectory, std::less<>> trajectories;
    //! Faults at fixed times.
    std::vector<Fault> faults;
    //! Faults drawn at random.
    std::vector<RandomFault> random_faults;
    //! Where the beliefs about each object come from.
    PerceptionSpec perception;
    //! Where the base pose the skills read comes from (every robot).
    LocalizationFidelity localization = LocalizationFidelity::Truth;
    //! What the microphones give of a sentence: the words, or the words
    //! and their meaning.
    HearingFidelity hearing = HearingFidelity::Text;
    //! The hour at the start of each run of the simulated clock, as the
    //! time since midnight (@c clock: @c { time_of_day: "09:40" }).
    Seconds start_of_day{ 0.0 };
    //! What the actors of the world do (see StorySpec.hpp).
    StorySpec story;
    //! Values the scenario logic reads (gains, model choices...).
    ConfigNode parameters;
    //! The inputs of the scenario, with their value for this run.
    InputValues inputs;
    //! A person talks to the robot (see DialogSpec); none when unset.
    std::optional<DialogSpec> dialog;
};

// ----------------------------------------------------------------------------
//! Checks the rules a world must follow before robots are built from it.
//!
//! A world file and a description written in C++ follow the same rules, so
//! both paths call this function: one robot at least; entity ids not empty,
//! without '.', not repeated; a model for a robot or a tool; a box for a
//! primitive body; a prop is a shape without physics; sensors and a home
//! posture only on robots and tools; an attachment names another entity
//! (a tool lands its tool_mount on the flange of a robot, one tool per
//! robot, two levels of nesting at most); a tool touches other entities;
//! device names are unique on their robot (resource @c <robot>.<device>).
//!
//! @code
//! robotik::CellDesc world;   // no entity
//! robotik::Result<void> const checked = robotik::validate(world);
//! // checked.error() == "world: a robot, or a device of the cell (cell:), is required"
//! @endcode
//!
//! This check does not open robot model files. A missing file is reported when
//! the robot is built. A world id is optional here; the file reader requires
//! one.
//! @param p_world The world to check.
//! @return Fails with the first broken rule, named by world and entity.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> validate(CellDesc const& p_cell,
                                    MissionSpec const& p_mission);

} // namespace robotik
