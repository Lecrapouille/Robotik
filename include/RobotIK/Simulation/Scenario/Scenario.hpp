// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Scenario.hpp
//! Describes a run in a world: what happens, when it stops, and what must be
//! checked.
//!
//! The scenario names its world (@ref World.hpp), the events applied during
//! the run (faults), when the run stops and what is checked
//! (@ref Assertions.hpp). It does not say how the robot solves the task: the
//! @c controller section only gives the default strategy, which an
//! experiment may replace.
//!
//! @code
//! scenario:
//!   id: pick_and_place
//!   description: Pick the red cube and put it in the box.
//!   world: worlds/manipulation_cell.world.yaml
//!   seed: 42
//!   controller:
//!     behavior_tree: scenarios/pick_and_place.bt.yaml
//!     # or, instead of a tree, a goal for the PDDL planner (PlannerSpec):
//!     # planner:
//!     #   domain: scenarios/pick_and_place.domain.pddl
//!     #   goal:
//!     #     - (in red_cube box)
//!   trajectories:                          # see Trajectory.hpp
//!     drop: scenarios/trajectories/drop.trajectory.yaml
//!   faults:
//!     - { at: 4.0, resource: wrist_camera, action: disable }
//!     - { resource: gripper, rate: 0.01 }
//!   perception:                            # where beliefs come from
//!     fidelity: sensed                     # truth | noisy_truth | sensed
//!     overrides: { red_cube: truth }       # per object
//!   timeout: 30
//!   stop_when: (inside red_cube box)       # optional
//!   inputs:                                # see ScenarioInput
//!     cube_x: { range: [0.3, 0.5], step: 0.1 }
//!   parameters:                            # free, read by the scenario logic
//!     approach_height: 0.10
//!   assertions:
//!     - controller.success
//!     - (inside red_cube box)
//! @endcode
//!
//! The perception fidelity says where the beliefs of the robot come from (see
//! doc/reference/glossary.md): @c sensed runs the detectors on the camera
//! images; @c truth copies the true pose of the objects, as a mock of the
//! detectors; @c noisy_truth adds noise, delay and misses to it. Only a
//! @c sensed level has the cameras drawn: a host without OpenGL refuses it
//! when a camera needs pictures (doc/concepts/12-simulated-and-real-sensors.md);
//! the key @c blind is removed and gives a load error. The run report tells
//! which level each run used.
//!
//! Files are relative to the package root and stay inside it
//! (@ref PackagePath.hpp).
//!
//! @par Contract
//! - Promises: @c loadScenario returns a @c Result — the message names the file
//!   and the field to fix.
//! - Expects: paths start at the package root.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Faults/Faults.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"
#include "RobotIK/Simulation/Scenario/Trajectory.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Simulation/Story/StorySpec.hpp"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{
// ****************************************************************************
//! The two files of a scenario, still editable (see @ref ConfigNode).
//!
//! Change values here, then interpret with @ref readScenario. This is how
//! an experiment applies its @c overrides.
//!
//! @code
//! robotik::ScenarioSource source = robotik::loadScenarioSource(file).take();
//! (void)robotik::overrideValue(source, "world.entities.easel.friction",
//! robotik::ConfigNode("0.05")); (void)robotik::overrideValue(source, "scenario.timeout",
//! robotik::ConfigNode("60")); robotik::Scenario const scenario =
//! robotik::readScenario(source, assets).take();
//! @endcode
// ****************************************************************************
struct ScenarioSource
{
    //! Root of the scenario file (holds @c scenario:).
    ConfigNode scenario;
    //! Path of the scenario file.
    std::filesystem::path scenario_file;
    //! Package root: the folder of @c plugin.yaml. File names start there.
    std::filesystem::path package;
    //! Root of the world file (holds @c world:).
    ConfigNode world;
    //! Path of the world file.
    std::filesystem::path world_file;
    //! Values chosen for the inputs of the scenario, by name, as text
    //! (@c robotik-run @c --input, an experiment). An input not given here
    //! takes its default.
    std::map<std::string, std::string, std::less<>> inputs;
    //! The language model chosen by the person who runs it (@c robotik-run
    //! @c --llm, the Model list of the Conversation panel): a name of
    //! @ref findLlmFiles that replaces @c dialog.model. Empty: the model of
    //! the scenario. A scenario without @c dialog: ignores it.
    std::string llm;
};

// ****************************************************************************
//! One input of a scenario, as its file declares it: what may change from
//! one run to the next, and its limits.
//!
//! @code
//! inputs:
//!   says_first: { one_of: [nothing, name, all] }      # default: the first
//!   arrival:    { range: [-1200, 2400], step: 600 }   # default: the min
//!   speed:      { uniform: [0.8, 1.2] }               # default: the middle
//!   noise:      { normal: { mean: 0, sigma: 0.01 } }  # default: the mean
//!   host_here:  { one_of: [true, false], default: false }
//! @endcode
//!
//! The value of a run replaces @c ${input.name} in the scenario and world
//! files before they are read; the conditions read it with @c (input x).
// ****************************************************************************
struct ScenarioInput
{
    //! How the values are given.
    enum class Kind : std::uint8_t
    {
        OneOf,   //!< A list of values (texts, numbers, booleans).
        Range,   //!< From min to max, every step (any value when step is 0).
        Uniform, //!< Any number from min to max.
        Normal   //!< Any number, around a mean.
    };

    //! Name, read by @c ${input.name} and @c (input name).
    std::string name;
    //! How the values are given.
    Kind kind = Kind::OneOf;
    //! The values of a @ref Kind::OneOf, as written.
    std::vector<std::string> choices;
    //! Bounds of a @ref Kind::Range or @ref Kind::Uniform.
    double min = 0.0;
    double max = 0.0;
    //! Step of a @ref Kind::Range; 0 for any value.
    double step = 0.0;
    //! Mean and standard deviation of a @ref Kind::Normal.
    double mean = 0.0;
    double sigma = 0.0;
    //! The value when the run does not choose one.
    std::string fallback;
};

//! Time limit of a scenario with @c dialog.user lines and no @c timeout:,
//! in simulated seconds.
inline constexpr double DIALOG_TIMEOUT_S = 120.0;

// ****************************************************************************
//! Interpreted scenario: a @ref CellDesc (what exists) and a
//! @ref MissionSpec (what the robots must do), plus how the run is judged
//! (time limit, stop condition, assertions).
//!
//! A scenario keeps the same descriptions used by a C++ program. A test can
//! load them, change a controller or position, then build the run. The run does
//! not change these descriptions. Project-specific settings go in @c
//! scenario.parameters; the project reads and checks them. The standard readers
//! check all other keys during loading.
//!
//! @code
//! auto const assets = robotik::AssetResolver::standard();
//! robotik::Scenario const scenario = robotik::require(robotik::loadScenario(file, assets));
//! std::cout << scenario.mission.id << ": " << scenario.cell.entities.size()
//!           << " entities, timeout " << scenario.timeout.value() << " s\n";
//! double const h = robotik::require(
//!     scenario.parameters.number("approach_height", 0.1));
//! @endcode
// ****************************************************************************
struct Scenario
{
    //! What exists: robots, objects, physics fidelity (the world file).
    CellDesc cell;
    //! The job shared by real and simulated robots.
    MissionSpec mission;
    //! World events and plugin settings belong to an episode.
    std::vector<Fault> faults;
    std::vector<RandomFault> random_faults;
    StorySpec story;
    ConfigNode parameters;
    //! Free text for the user.
    std::string description;
    //! File the scenario was read from.
    std::filesystem::path file;
    //! Simulated time limit; zero means none. Not written with
    //! @c dialog.user lines: @ref DIALOG_TIMEOUT_S, a safety limit, since
    //! such a run ends by itself when the last sentence is done.
    Seconds timeout{};
    //! Condition ending the run as soon as it holds; empty for none.
    std::string stop_when;
    //! What is checked during and at the end of the run.
    std::vector<AssertionSpec> assertions;
    //! What may change from one run to the next; the values of this run
    //! are in @c mission.inputs.
    std::vector<ScenarioInput> inputs;
    //! Conditions on the inputs that every run must meet (checked at load).
    std::vector<std::string> constraints;
};

// ----------------------------------------------------------------------------
//! Reads the inputs a scenario declares, without reading the rest.
//!
//! An experiment that generates its runs needs the inputs of a scenario
//! and their limits before it builds any run.
//! @param p_scenario The @c scenario: section of a scenario file.
//! @return The inputs, in file order; fails on a declaration that does not
//!   fit, naming it.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::vector<ScenarioInput>>
readInputDeclarations(ConfigNode const& p_scenario);

// ----------------------------------------------------------------------------
//! The value of every input for a run: the given one, else the default.
//! @param p_inputs The declared inputs.
//! @param p_given Values chosen by the run, as text, by name.
//! @return The values; fails on an unknown name or a value outside its
//!   input.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<InputValues>
chooseInputs(std::vector<ScenarioInput> const& p_inputs,
             std::map<std::string, std::string, std::less<>> const& p_given);

// ----------------------------------------------------------------------------
//! Finds the first constraint of a scenario that the values of a run break.
//! @param p_constraints Conditions on the inputs only.
//! @param p_values The values of the run.
//! @return The index of the first constraint broken, or the number of
//!   constraints when every one holds; fails on a constraint that does not
//!   compile.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::size_t>
brokenConstraint(std::vector<std::string> const& p_constraints,
                 InputValues const& p_values);

// ----------------------------------------------------------------------------
//! Checks the constraints of a scenario on the values of a run.
//! @param p_constraints Conditions on the inputs only, e.g.
//!   @c (implies (input a x) (> (input b) 0)).
//! @param p_values The values of the run.
//! @return Fails on a constraint that does not compile, or that the values
//!   break: the message gives the values.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
checkConstraints(std::vector<std::string> const& p_constraints,
                 InputValues const& p_values);

// ----------------------------------------------------------------------------
//! Reads the scenario file and the world file it names.
//! @param p_scenario A @c x.scenario.yaml file.
//! @return Both trees, not interpreted yet; fails when a file is missing or
//!   unreadable.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<ScenarioSource> loadScenarioSource(std::filesystem::path const& p_scenario);

// ----------------------------------------------------------------------------
//! Changes one value before interpretation.
//! @param p_source Trees to change.
//! @param p_path Starts with @c scenario. or @c world., e.g.
//!   @c world.entities.easel.friction.
//! @param p_value New value.
//! @return Fails for another prefix or a broken path.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> overrideValue(ScenarioSource& p_source,
                                         std::string_view p_path,
                                         ConfigNode p_value);

// ----------------------------------------------------------------------------
//! Interprets the two files of a scenario.
//! @param p_source Scenario and world trees, maybe overridden.
//! @param p_assets Resolves the model names.
//! @return The scenario; the error names the file and the field at fault, or
//!   a model missing from @p_assets.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Scenario> readScenario(ScenarioSource const& p_source,
                                            AssetResolver const& p_assets);

// ----------------------------------------------------------------------------
//! Reads and interprets a scenario file and its world.
//! @param p_path A @c x.scenario.yaml file.
//! @param p_assets Resolves the model names.
//! @return The scenario, or the error of @ref loadScenarioSource or
//!   @ref readScenario.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Result<Scenario> loadScenario(std::filesystem::path const& p_path,
                                                   AssetResolver const& p_assets)
{
    ROBOTIK_TRY_LET(source, loadScenarioSource(p_path));
    return readScenario(source, p_assets);
}

//! Validate the physical world and all references from the story.
[[nodiscard]] Result<void> validate(Scenario const& p_scenario);

} // namespace robotik
