// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Scenario/DialogFile.hpp"

#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"
#include "runtime/Common/Text.hpp"

#include "MissionFile.hpp"
#include "StoryReader.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <tuple>

namespace robotik
{

// -----------------------------------------------------------------------------
Result<ScenarioSource>
loadScenarioSource(std::filesystem::path const& p_scenario)
{
    ScenarioSource source;
    source.scenario_file =
        std::filesystem::absolute(p_scenario).lexically_normal();
    ROBOTIK_TRY_ASSIGN(source.package, packageRoot(source.scenario_file));
    ROBOTIK_TRY_ASSIGN(source.scenario, ConfigNode::load(source.scenario_file));
    ROBOTIK_TRY(source.scenario.read(p_scenario.string(), { "scenario" }));
    ConfigNode const& scenario = source.scenario.at("scenario");
    if (!scenario.isMap())
    {
        return failure(p_scenario.string() + ": no 'scenario:' section");
    }
    std::string const world = scenario.text("world");
    if (world.empty())
    {
        return failure(p_scenario.string() + ": scenario.world is required");
    }
    if (auto file = packageFile(source.package, world); file)
    {
        source.world_file = file.take();
    }
    else
    {
        return failure(p_scenario.string() + ": scenario.world " +
                       file.error());
    }
    ROBOTIK_TRY_ASSIGN(source.world, ConfigNode::load(source.world_file));
    ROBOTIK_TRY(source.world.read(source.world_file.string(), { "world" }));
    return source;
}

// -----------------------------------------------------------------------------
Result<void> overrideValue(ScenarioSource& p_source,
                           std::string_view p_path,
                           ConfigNode p_value)
{
    if (p_path.starts_with("world."))
    {
        return p_source.world.set(p_path, std::move(p_value));
    }
    if (p_path.starts_with("scenario."))
    {
        return p_source.scenario.set(p_path, std::move(p_value));
    }
    return failure("Override '" + std::string(p_path) +
                   "' must start with scenario. or world.");
}

// -----------------------------------------------------------------------------
//! Maps the words abstract and rigid onto the fidelity enum.
static Result<PhysicsFidelity> readFidelity(ConfigNode const& p_node)
{
    std::string const& text = p_node.scalar();
    if (text != "abstract" && text != "rigid")
    {
        return failure(text == "contact"
                           ? "contact is not available yet (abstract or rigid)"
                           : "a physics fidelity is abstract or rigid, not '" +
                                 text + "'");
    }
    return text == "rigid" ? PhysicsFidelity::Rigid : PhysicsFidelity::Abstract;
}

// -----------------------------------------------------------------------------
Result<void> readPhysics(PhysicsSpec& p_physics, ConfigNode const& p_node)
{
    using Backend = PhysicsSpec::Backend;
    ROBOTIK_TRY(
        p_node.read("physics",
                    { { "backend",
                        p_physics.backend,
                        { { "mujoco", Backend::Mujoco },
                          { "external", Backend::External } } },
                      { "metrics", p_physics.external_metrics },
                      { "queries", p_physics.external_queries },
                      { "fidelity", p_physics.fidelity, readFidelity },
                      "overrides",
                      { "locomotion",
                        p_physics.locomotion,
                        { { "ideal", LocomotionFidelity::Ideal },
                          { "kinematic", LocomotionFidelity::Kinematic },
                          { "dynamic", LocomotionFidelity::Dynamic } } } }));
    if (p_physics.backend != Backend::External &&
        (p_node.has("metrics") || p_node.has("queries")))
    {
        return failure("physics.metrics and physics.queries: only another "
                       "simulator sends them (backend: external)");
    }
    for (auto const& [id, level] : p_node.at("overrides").entries())
    {
        ROBOTIK_TRY_LET(fidelity,
                        within("physics.overrides." + id, readFidelity(level)));
        p_physics.overrides.emplace(id, fidelity);
    }
    return success();
}

// ----------------------------------------------------------------------------
//! Reads a perception level name: "sensed", "noisy_truth" or "truth".
//! @param p_node The @c perception: node, or its @c overrides:.
//! @param p_key The key of the level.
//! @return The level, or why the word is not one.
// ----------------------------------------------------------------------------
static Result<PerceptionFidelity> readPerceptionLevel(ConfigNode const& p_node,
                                                      std::string const& p_key)
{
    static std::map<std::string, PerceptionFidelity, std::less<>> const LEVELS{
        { "sensed", PerceptionFidelity::Sensed },
        { "noisy_truth", PerceptionFidelity::NoisyTruth },
        { "truth", PerceptionFidelity::Truth },
    };
    auto const found = LEVELS.find(p_node.scalar());
    if (found == LEVELS.end())
    {
        return failure(p_key + " must be sensed, noisy_truth or truth, not '" +
                       p_node.scalar() + "'");
    }
    return found->second;
}

// ----------------------------------------------------------------------------
//! Reads the @c perception: section.
//! @param p_scenario Scenario to fill.
//! @param p_node The @c perception: node (may be null).
// ----------------------------------------------------------------------------
static Result<void> readPerception(Scenario& p_scenario,
                                   ConfigNode const& p_node)
{
    // The level no longer depends on a window: say what to write instead.
    if (p_node.has("blind"))
    {
        return failure(
            "perception.blind is removed: the run is the same with or without "
            "a "
            "window. Write perception.fidelity: truth (or noisy_truth) to give "
            "the true poses, or sensed (the default) for the camera pictures, "
            "drawn by robotik-sim (--headless draws them offscreen)");
    }
    PerceptionSpec& perception = p_scenario.mission.perception;
    ROBOTIK_TRY(p_node.read("perception",
                            { "fidelity",
                              "overrides",
                              "noise",
                              { "max_age", perception.max_age },
                              { "frame",
                                perception.frame,
                                { { "robot", BeliefFrame::Robot },
                                  { "world", BeliefFrame::World } } },
                              "tracking" }));
    if (p_node.has("fidelity"))
    {
        ROBOTIK_TRY_ASSIGN(
            perception.fidelity,
            readPerceptionLevel(p_node.at("fidelity"), "perception.fidelity"));
    }
    for (auto const& [id, level] : p_node.at("overrides").entries())
    {
        ROBOTIK_TRY_ASSIGN(
            perception.overrides[id],
            readPerceptionLevel(level, "perception.overrides." + id));
    }
    ROBOTIK_TRY(
        p_node.at("noise").read("perception.noise",
                                { { "sigma", perception.noise.sigma },
                                  { "dropout", perception.noise.dropout },
                                  { "range", perception.noise.range } }));
    ConfigNode const& tracking = p_node.at("tracking");
    ROBOTIK_TRY_LET(on,
                    tracking.isMap() ? true : p_node.flag("tracking", false));
    if (on)
    {
        Beliefs::Tracking& settings = perception.tracking.emplace();
        ROBOTIK_TRY(
            tracking.read("perception.tracking",
                          { { "range", settings.range },
                            { "smallest_size", settings.smallest_size } }));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Loads the files of @c story.imports: x.story.yaml files of the package.
static Result<std::vector<StoryImport>>
storyImports(std::filesystem::path const& p_root, ConfigNode const& p_node)
{
    if (!p_node.isNull() && !p_node.isSequence())
    {
        return failure("story.imports must be a list of x.story.yaml files");
    }
    return readEach(p_node,
                    [&](ConfigNode const& p_item) -> Result<StoryImport>
                    {
                        std::string const& name = p_item.scalar();
                        ROBOTIK_TRY_LET(path, packageFile(p_root, name));
                        if (fileRole(path) != FileRole::Story)
                        {
                            return failure("story.imports: '" + name +
                                           "' is not a x.story.yaml file");
                        }
                        ROBOTIK_TRY_LET(node, ConfigNode::load(path));
                        return StoryImport{ name, std::move(node) };
                    });
}

// -----------------------------------------------------------------------------
//! Reads @c controller: what drives the robots, one thing at a time.
//! @return True when it gives one.
static Result<bool> readController(MissionSpec& p_mission,
                                   ConfigNode const& p_node,
                                   std::filesystem::path const& p_root)
{
    ControllerSpec& controller = p_mission.controller;
    ROBOTIK_TRY(p_node.read(
        "controller",
        { { "behavior_tree", controller.behavior_tree, fileOf(p_root) },
          { "arguments", controller.arguments },
          "planner",
          { "grafcet",
            controller.grafcet,
            [&](ConfigNode const& p_grafcet)
            { return readGrafcet(p_root, p_grafcet); } },
          "knowledge",
          { "decision_period", controller.decision_period } }));
    if (!(controller.decision_period.value() >= 0.0) ||
        !std::isfinite(controller.decision_period.value()))
    {
        return failure(
            "controller.decision_period must be zero or a positive time (s)");
    }
    bool const tree = p_node.has("behavior_tree");
    bool const planner = p_node.has("planner");
    bool const grafcet = p_node.has("grafcet");
    if (p_node.has("arguments") && !tree)
    {
        return failure("controller.arguments are those of a behavior_tree: "
                       "give one");
    }
    if (static_cast<int>(tree) + static_cast<int>(planner) +
            static_cast<int>(grafcet) >
        1)
    {
        return failure("controller: give one of behavior_tree, planner or "
                       "grafcet, not both");
    }
    if (planner)
    {
        ROBOTIK_TRY(readPlanner(p_mission, p_root, p_node.at("planner")));
    }
    if (p_node.has("knowledge"))
    {
        // A tree or a GRAFCET reasons with the words of a domain too.
        if (!tree && !grafcet)
        {
            return failure("controller.knowledge goes with a behavior_tree or "
                           "a grafcet; a planner has its own domain");
        }
        ConfigNode const& knowledge = p_node.at("knowledge");
        ROBOTIK_TRY(knowledge.read("controller.knowledge",
                                   { "domain", "facts", "rules" }));
        ROBOTIK_TRY_ASSIGN(
            p_mission.knowledge,
            readKnowledge(p_root, knowledge, "controller.knowledge"));
    }
    return tree || planner || grafcet;
}

// -----------------------------------------------------------------------------
//! Reads @c clock: the time of day at the start of the run.
static Result<Seconds> readClock(ConfigNode const& p_node)
{
    std::string time_of_day;
    Seconds offset(0.0);
    ROBOTIK_TRY(p_node.read(
        "clock", { { "time_of_day", time_of_day }, { "offset", offset } }));
    if (time_of_day.empty())
    {
        return failure("clock.offset moves a time_of_day: give one");
    }
    ROBOTIK_TRY_LET(hour,
                    within("clock.time_of_day", parseTimeOfDay(time_of_day)));
    return hour + offset;
}

// -----------------------------------------------------------------------------
//! Reads the scenario section itself (not its world).
static Result<void> readScenarioSection(Scenario& p_scenario,
                                        ConfigNode const& p_node,
                                        std::filesystem::path const& p_root)
{
    Scenario& scenario = p_scenario;
    ConfigNode const& node = p_node;
    SimulatedMissionSpec& mission = scenario.mission;

    // The keys with one value are read here; those in quotes alone are read
    // below, each by its own function.
    double seed = 0.0;
    std::optional<Seconds> timeout;
    ROBOTIK_TRY(
        node.read("scenario",
                  { { "id", mission.id },
                    { "description", scenario.description },
                    { "seed", seed },
                    "world",
                    "controller",
                    "mission",
                    "trajectories",
                    "faults",
                    "perception",
                    { "localization",
                      mission.localization,
                      { { "truth", LocalizationFidelity::Truth },
                        { "plugin", LocalizationFidelity::Plugin } } },
                    "hearing",
                    { "dialog",
                      mission.dialog,
                      [&](ConfigNode const& p_dialog)
                      { return readDialog(p_root, p_dialog); } },
                    { "clock", mission.start_of_day, readClock },
                    "physics",
                    { "timeout", timeout },
                    { "stop_when", scenario.stop_when },
                    "story",
                    "parameters",
                    "inputs",
                    "constraints",
                    { "assertions", scenario.assertions, readAssertions } }));
    if (mission.id.empty())
    {
        return failure("scenario.id is required");
    }

    // Who decides: a controller, or a role that decides by itself.
    mission.seed = static_cast<std::uint64_t>(seed);
    mission.parameters = node.at("parameters");
    ROBOTIK_TRY_LET(driven,
                    readController(mission, node.at("controller"), p_root));
    if (node.has("mission"))
    {
        if (driven)
        {
            return failure("mission: decides by itself: remove "
                           "controller.behavior_tree, controller.planner or "
                           "controller.grafcet (planning: of the mission sets "
                           "the planner)");
        }
        ROBOTIK_TRY(readMission(
            mission, p_root, node.at("mission"), node.at("dialog")));
    }

    // The files it names must exist, even if they are read later.
    for (auto const& [name, file] : node.at("trajectories").entries())
    {
        if (!file.isScalar())
        {
            return failure("trajectories." + name + " must be a file name");
        }
        // Read this after the world description. The robot model identifies the
        // unit of each joint.
        ROBOTIK_TRY(packageFile(p_root, file.scalar()));
    }

    // What goes wrong during the run.
    for (ConfigNode const& fault : node.at("faults").items())
    {
        if (!fault.has("rate") && !fault.has("action"))
        {
            return failure("faults: action must be disable or restore");
        }
        ROBOTIK_TRY(
            readFault(fault, "faults", mission.faults, mission.random_faults));
    }

    // What is simulated, and how precisely.
    ROBOTIK_TRY(readPerception(scenario, node.at("perception")));
    ROBOTIK_TRY(readPhysics(scenario.cell.physics, node.at("physics")));
    ROBOTIK_TRY(node.at("hearing").read(
        "hearing",
        { { "fidelity",
            mission.hearing,
            { { "text", HearingFidelity::Text },
              { "meaning", HearingFidelity::Meaning } } } }));
    // A dialog played by user: lines ends by itself (DialogDone); a safety
    // timeout still stops a robot that never becomes idle.
    bool const scripted = mission.dialog && !mission.dialog->user.empty();
    scenario.timeout =
        timeout.value_or(Seconds(scripted ? DIALOG_TIMEOUT_S : 0.0));

    // The people, and what they do.
    ROBOTIK_TRY_LET(imports,
                    storyImports(p_root, node.at("story").at("imports")));
    ROBOTIK_TRY_ASSIGN(mission.story, readStory(node.at("story"), imports));
    return success();
}

// -----------------------------------------------------------------------------
//! True when @p_name can follow @c input. in a file and stand in a condition.
static bool isInputName(std::string const& p_name)
{
    return !p_name.empty() &&
           std::ranges::all_of(
               p_name,
               [](char p_char) noexcept
               {
                   return std::isalnum(static_cast<unsigned char>(p_char)) !=
                              0 ||
                          p_char == '_' || p_char == '-';
               });
}

// -----------------------------------------------------------------------------
//! Reads two numbers @c [a, b] with a <= b.
static Result<std::pair<double, double>> readBounds(ConfigNode const& p_node,
                                                    std::string const& p_where)
{
    if (!p_node.isSequence() || p_node.items().size() != 2U ||
        !p_node.items()[0].asNumber() || !p_node.items()[1].asNumber())
    {
        return failure(p_where + " takes [min, max]");
    }
    double const low = *p_node.items()[0].asNumber();
    double const high = *p_node.items()[1].asNumber();
    if (high < low)
    {
        return failure(p_where + ": min is greater than max");
    }
    return std::pair{ low, high };
}

// -----------------------------------------------------------------------------
//! Reads the declaration of one input.
static Result<ScenarioInput> readInput(std::string const& p_name,
                                       ConfigNode const& p_node)
{
    std::string const where = "inputs." + p_name;
    if (!isInputName(p_name))
    {
        return failure(where + ": a name of letters, digits, _ and -");
    }

    // Exactly one key says how the value is drawn.
    int const kinds = static_cast<int>(p_node.has("one_of")) +
                      static_cast<int>(p_node.has("range")) +
                      static_cast<int>(p_node.has("uniform")) +
                      static_cast<int>(p_node.has("normal"));
    ScenarioInput input;
    input.name = p_name;
    ROBOTIK_TRY(p_node.read(where,
                            { { "one_of", input.choices },
                              "range",
                              { "step", input.step },
                              "uniform",
                              "normal",
                              "default" }));
    if (kinds != 1)
    {
        return failure(where + " takes one of one_of, range, uniform, normal");
    }
    if (input.step < 0.0)
    {
        return failure(where + ".step is not negative");
    }

    // Each kind has its own default: the first choice, the mean, the first
    // end or the middle.
    if (p_node.has("one_of"))
    {
        input.kind = ScenarioInput::Kind::OneOf;
        if (input.choices.empty())
        {
            return failure(where + ".one_of takes a list of values");
        }
        input.fallback = input.choices.front();
    }
    else if (p_node.has("normal"))
    {
        input.kind = ScenarioInput::Kind::Normal;
        ConfigNode const& normal = p_node.at("normal");
        ROBOTIK_TRY(
            normal.read(where + ".normal",
                        { { "mean", input.mean }, { "sigma", input.sigma } }));
        if (input.sigma < 0.0)
        {
            return failure(where + ".normal.sigma is not negative");
        }
        input.fallback = normal.text("mean", "0");
    }
    else
    {
        bool const evenly = p_node.has("range");
        std::string const key = evenly ? "range" : "uniform";
        input.kind =
            evenly ? ScenarioInput::Kind::Range : ScenarioInput::Kind::Uniform;
        ROBOTIK_TRY_LET(bounds, readBounds(p_node.at(key), where + "." + key));
        std::tie(input.min, input.max) = bounds;
        input.fallback = evenly ? p_node.at(key).items()[0].scalar()
                                : formatNumber((input.min + input.max) / 2.0);
    }

    // The default written in the file wins.
    input.fallback = p_node.text("default", input.fallback);
    return input;
}

// -----------------------------------------------------------------------------
//! The value of @p_input for @p_text, or why the input cannot take it.
static Result<InputValue> inputValue(ScenarioInput const& p_input,
                                     std::string const& p_text)
{
    InputValue value;
    value.text = p_text;
    value.choices = p_input.choices;
    if (p_text == "true" || p_text == "false")
    {
        value.number = p_text == "true" ? 1.0 : 0.0;
    }
    else
    {
        value.number = ConfigNode(p_text).asNumber();
    }
    std::string const where = "input '" + p_input.name + "' = '" + p_text + "'";
    if (p_input.kind == ScenarioInput::Kind::OneOf)
    {
        if (std::ranges::find(p_input.choices, p_text) == p_input.choices.end())
        {
            return failure(where + ": not one of " + joined(p_input.choices));
        }
        return value;
    }
    if (!value.number)
    {
        return failure(where + ": a number is expected");
    }
    double const number = *value.number;
    if (p_input.kind == ScenarioInput::Kind::Normal)
    {
        return value;
    }
    if (number < p_input.min || number > p_input.max)
    {
        return failure(where + ": outside [" + formatNumber(p_input.min) +
                       ", " + formatNumber(p_input.max) + "]");
    }
    if (p_input.kind == ScenarioInput::Kind::Range && p_input.step > 0.0)
    {
        double const steps = (number - p_input.min) / p_input.step;
        if (std::abs(steps - std::round(steps)) > 1e-9)
        {
            return failure(where + ": not on a step of " +
                           formatNumber(p_input.step) + " from " +
                           formatNumber(p_input.min));
        }
    }
    return value;
}

// -----------------------------------------------------------------------------
Result<std::vector<ScenarioInput>>
readInputDeclarations(ConfigNode const& p_scenario)
{
    std::vector<ScenarioInput> inputs;
    for (auto const& [name, node] : p_scenario.at("inputs").entries())
    {
        ROBOTIK_TRY_LET(input, readInput(name, node));
        inputs.push_back(std::move(input));
    }
    return inputs;
}

// -----------------------------------------------------------------------------
Result<InputValues>
chooseInputs(std::vector<ScenarioInput> const& p_inputs,
             std::map<std::string, std::string, std::less<>> const& p_given)
{
    for (auto const& [name, text] : p_given)
    {
        if (std::ranges::find(p_inputs, name, &ScenarioInput::name) ==
            p_inputs.end())
        {
            return failure(
                "the scenario has no input '" + name + "' (known: " +
                (p_inputs.empty()
                     ? "none"
                     : joined(p_inputs, ", ", &ScenarioInput::name)) +
                ")");
        }
    }
    InputValues values;
    for (ScenarioInput const& input : p_inputs)
    {
        auto const given = p_given.find(input.name);
        std::string const& text =
            given != p_given.end() ? given->second : input.fallback;
        ROBOTIK_TRY_LET(value, inputValue(input, text));
        values.emplace(input.name, std::move(value));
    }
    return values;
}

// -----------------------------------------------------------------------------
Result<std::size_t>
brokenConstraint(std::vector<std::string> const& p_constraints,
                 InputValues const& p_values)
{
    ConditionVocabulary vocabulary;
    vocabulary.queries.push_back(inputQuery(p_values));
    for (std::size_t i = 0U; i < p_constraints.size(); ++i)
    {
        ROBOTIK_TRY_LET(condition,
                        within("constraint '" + p_constraints[i] + "'",
                               compileCondition(p_constraints[i], vocabulary)));
        Evaluation const verdict = evaluate(condition, Metrics{});
        if (!verdict.known || !verdict.holds)
        {
            return i;
        }
    }
    return p_constraints.size();
}

// -----------------------------------------------------------------------------
Result<void> checkConstraints(std::vector<std::string> const& p_constraints,
                              InputValues const& p_values)
{
    ROBOTIK_TRY_LET(broken, brokenConstraint(p_constraints, p_values));
    if (broken == p_constraints.size())
    {
        return success();
    }
    std::string const values =
        joined(p_values,
               ", ",
               [](auto const& p_pair)
               { return p_pair.first + "=" + p_pair.second.text; });
    return failure("the inputs (" + values + ") break the constraint '" +
                   p_constraints[broken] + "'");
}

// -----------------------------------------------------------------------------
//! Reads the inputs and the constraints, chooses the value of each input
//! (given in @p_given, else its default) and checks the constraints.
static Result<void>
readInputs(Scenario& p_scenario,
           ConfigNode const& p_node,
           std::map<std::string, std::string, std::less<>> const& p_given)
{
    ROBOTIK_TRY_ASSIGN(p_scenario.inputs, readInputDeclarations(p_node));
    ROBOTIK_TRY_ASSIGN(p_scenario.mission.inputs,
                       chooseInputs(p_scenario.inputs, p_given));
    for (ConfigNode const& item : p_node.at("constraints").items())
    {
        p_scenario.constraints.push_back(item.isScalar() ? item.scalar()
                                                         : std::string());
    }
    return checkConstraints(p_scenario.constraints, p_scenario.mission.inputs);
}

// -----------------------------------------------------------------------------
//! Copy of @p_root where each @c ${input.x} is the value of the input @c x.
//! Other @c ${name} stay: they are the arguments of story behaviors.
static Result<ConfigNode> withInputs(ConfigNode const& p_root,
                                     InputValues const& p_inputs)
{
    return substitute(
        p_root,
        [&p_inputs](
            std::string_view p_name) -> Result<std::optional<ConfigNode>>
        {
            if (!p_name.starts_with("input."))
            {
                return std::optional<ConfigNode>();
            }
            std::string_view const name = p_name.substr(6U);
            auto const found = p_inputs.find(name);
            if (found == p_inputs.end())
            {
                return failure("'${" + std::string(p_name) +
                               "}': the scenario has no input '" +
                               std::string(name) + "'");
            }
            return std::optional<ConfigNode>(ConfigNode(found->second.text));
        });
}

// -----------------------------------------------------------------------------
Result<Scenario> readScenario(ScenarioSource const& p_source,
                              AssetResolver const& p_assets)
{
    std::filesystem::path const& root = p_source.package;
    std::string const where = p_source.scenario_file.string();

    Scenario scenario;
    scenario.cell.assets = p_assets;
    scenario.file = p_source.scenario_file;
    // The inputs first: their values go into both files before they are read.
    ROBOTIK_TRY(within(where,
                       readInputs(scenario,
                                  p_source.scenario.at("scenario"),
                                  p_source.inputs)));
    ROBOTIK_TRY_LET(
        scenario_root,
        within(where, withInputs(p_source.scenario, scenario.mission.inputs)));
    // The model chosen by the host replaces the one of the dialog.
    if (!p_source.llm.empty() && scenario_root.at("scenario").has("dialog"))
    {
        ROBOTIK_TRY(scenario_root.set("scenario.dialog.model",
                                      ConfigNode(p_source.llm)));
    }
    ROBOTIK_TRY_LET(
        world_root,
        within(p_source.world_file.string(),
               withInputs(p_source.world, scenario.mission.inputs)));
    ROBOTIK_TRY(within(
        where,
        readScenarioSection(scenario, scenario_root.at("scenario"), root)));

    ConfigNode const& world = world_root.at("world");
    if (!world.isMap())
    {
        return failure(p_source.world_file.string() + ": no 'world:' section");
    }
    // The world file gives the entities; the scenario file chose the
    // physics fidelity and the packs: keep them.
    ROBOTIK_TRY_LET(
        cell,
        within(p_source.world_file.string(), readWorld(world, root, p_assets)));
    cell.physics = std::move(scenario.cell.physics);
    cell.assets = std::move(scenario.cell.assets);
    scenario.cell = std::move(cell);
    for (auto const& [name, file] :
         scenario_root.at("scenario").at("trajectories").entries())
    {
        ROBOTIK_TRY_LET(path, packageFile(root, file.scalar()));
        ROBOTIK_TRY_LET(trajectory, loadTrajectory(path, scenario.cell));
        scenario.mission.trajectories.emplace(name, std::move(trajectory));
    }
    ROBOTIK_TRY(within(where, validate(scenario.cell, scenario.mission)));
    return scenario;
}

} // namespace robotik
