// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionSpec.hpp
//! Describes the job for the robots: how they decide, their saved paths,
//! where their beliefs come from, the dialog and other settings.
//!
//! Plain data: a program fills it in a few lines, or the Package layer reads
//! it from a scenario file (with what only a simulation has: faults, story,
//! parameters, in @c SimulatedMissionSpec).
//!
//! Why plain data: the same job must run from a scenario file in the
//! simulator and from C++ on a real robot, where there is no YAML reader
//! (librobotik-core has none). Keeping the reader in the simulation layer
//! lets a robot program link only librobotik-core and librobotik-rt
//! (doc/guides/run-a-mission-without-the-simulator.md).
//!
//! @par Contract
//! - Promises: plain data and free functions; nothing here reads a file.
//! - Expects: a robot named by a skill exists in the team.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"
#include "RobotIK/Autonomy/Grafcet/GrafcetSpec.hpp"
#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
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
//! @c (input x value) (doc/reference/04-scenario-file.md, Inputs).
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
//!   decision_period: 0.05                 # s between two decisions (0: each step)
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
    //! Values of the keys of the tree, such as @c object for
    //! @c Detect(${object}): the same tree serves other objects.
    std::map<std::string, std::string, std::less<>> arguments;
    //! Planner goal, or nothing.
    std::optional<PlannerSpec> planner;
    //! GRAFCET of an industrial cell, or nothing.
    std::optional<GrafcetSpec> grafcet;
    //! Time between two decisions: the tree, the planner, the GRAFCET or the
    //! role tick at this period; the skills and the robots move at each step
    //! (@c Mission::step). Zero: a decision at each step.
    Seconds decision_period{ 0.0 };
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
    //! Degradation of the @c noisy_truth level.
    TruthNoise noise;
    //! A belief older than this is unknown to the planner; infinite by
    //! default.
    Seconds max_age{ std::numeric_limits<double>::infinity() };
    //! Where the positions of the beliefs are written (@c frame: robot |
    //! world). A robot that walks or rolls and sees with a camera needs
    //! @c world: its base moves under what it saw.
    BeliefFrame frame = BeliefFrame::Robot;
    //! Track the objects seen by the cameras (@c tracking: true, or a map
    //! of settings): a doubt on each position, a statistical gate in place
    //! of the fixed one, and a confidence with a hysteresis
    //! (Beliefs::Tracking). Nothing: not tracked. Pair it with
    //! @c frame: world on a robot that moves.
    std::optional<Beliefs::Tracking> tracking;
};

// ----------------------------------------------------------------------------
//! @param p_perception Perception section.
//! @param p_id Entity id.
//! @return The level of that entity: its override, else the default.
// ----------------------------------------------------------------------------
[[nodiscard]] PerceptionFidelity fidelityOf(PerceptionSpec const& p_perception,
                                            std::string_view p_id);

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
        Queue,   //!< Does it later; with a role only (see RoleSpec).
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
//! A known way to reach a goal: a behavior tree or a GRAFCET, and the goal
//! it achieves (@c mission.recipes).
//!
//! Why: a planner finds a way, somebody who knows the work wrote a better
//! one. The recipe says what the tree is for; the mission then runs it when
//! somebody wants this goal, and plans when the recipe fails or does not
//! apply (doc/concepts/13-roles.md).
//!
//! @code{.yaml}
//! recipes:
//!   - achieves: (in ?cube box)        # what is true when it ends well
//!     when: (seen ?cube)              # when it may start
//!     behavior_tree: scenarios/quick_pick.bt.yaml   # Detect(${cube})...
//!     timeout: 40
//!   - achieves: (welded frame)
//!     exclusive: true                 # never replaced by a plan
//!     grafcet: { file: scenarios/weld.grafcet.json, success: X9 }
//! @endcode
//!
//! Limits: it serves a goal of one literal; the recipes are tried in the
//! order of the file, without a cost. A GRAFCET takes no argument.
// ****************************************************************************
struct Recipe
{
    //! The goal. An argument starting with @c ? takes any object.
    Literal achieves{};
    //! What must be known to be true to start it, on the arguments of
    //! @ref achieves. Empty: always.
    std::vector<Literal> when{};
    //! Behavior tree file, or empty. Its key @c cube is the object of
    //! @c ?cube: @c Detect(${cube}).
    std::filesystem::path behavior_tree{};
    //! GRAFCET, or nothing. It needs a @c success condition.
    std::optional<GrafcetSpec> grafcet{};
    //! Only the recipes may reach this goal: no plan when they fail. For a
    //! sequence that was checked and must not be improvised.
    bool exclusive = false;
    //! Time allowed on the clock of the mission; the recipe then failed.
    Seconds timeout{ std::numeric_limits<double>::infinity() };
};

// ****************************************************************************
//! The role of the robots (@c mission: of a scenario, or an
//! @c x.mission.yaml file): what they are for, not the steps to do.
//!
//! @code{.yaml}
//! mission:
//!   role: You are a waiter in a small cafe. Be polite and brief.
//!   serve: [ (on ?cup ?place) ]     # what a person may ask, in any words
//!   rest: [ (at station) ]          # when there is nothing else to do
//!   planning:                       # as controller.planner, without goal
//!     domain: scenarios/cafe.domain.pddl
//! @endcode
//!
//! The mission decides when to plan, to ask, to answer and to go back
//! (@ref Agenda). A capability is written once in C++, for every role: the
//! goals a person may ask (@ref PlanningDomain::offer), the facts a person
//! may tell (@ref PlanningDomain::ask), the skills. A role only chooses
//! among them.
// ****************************************************************************
struct RoleSpec
{
    //! Goals reached without being asked, together, at the start of a run.
    std::vector<Literal> goals{};
    //! What a person may ask, among the goals the logic offers. An argument
    //! starting with @c ? is said by the person, or asked by the robot; an
    //! object is always this one, and never asked: @c (in ?cube box). Empty:
    //! every goal offered.
    std::vector<Literal> serve{};
    //! What must stay true, for every object an argument starting with @c ?
    //! may be: @c (tidy ?toy). The robot restores what is false, one object
    //! at a time, the least work first (@ref PlanningDomain::estimate). A
    //! request passes before the next object.
    std::vector<Literal> keep{};
    //! How long the robot leaves an object of @ref keep that it could not
    //! restore.
    Seconds retry{ 30.0 };
    //! Goal of a robot with nothing else to do. A request interrupts it.
    std::vector<Literal> rest{};
    //! Known ways to reach some goals, tried in this order before the
    //! planner.
    std::vector<Recipe> recipes{};
    //! How long the robot waits for the answer to a question it asked.
    Seconds patience{ 30.0 };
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
    //! The inputs of the scenario, with their value for this run.
    InputValues inputs;
    //! A person talks to the robot (see DialogSpec); none when unset.
    std::optional<DialogSpec> dialog;
    //! What the robots are for. It replaces the behavior tree, the GRAFCET
    //! and the goal of the planner, and needs @c controller.planner for the
    //! domain (without goal); none when unset.
    std::optional<RoleSpec> role;
};

} // namespace robotik
