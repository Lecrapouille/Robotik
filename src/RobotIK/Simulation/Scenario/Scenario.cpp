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

#include "StoryReader.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <tuple>

namespace robotik
{

// -----------------------------------------------------------------------------
//! @p_result, its error prefixed with @p_where.
template <typename T>
static Result<T> prefixed(std::string const& p_where, Result<T> p_result)
{
    if (!p_result)
    {
        return failure(p_where + ": " + p_result.error());
    }
    return p_result;
}

// -----------------------------------------------------------------------------
//! Reads the faults a scenario injects on resources.
static Result<void> readFaults(Scenario& p_scenario, ConfigNode const& p_node)
{
    for (ConfigNode const& fault : p_node.items())
    {
        ROBOTIK_TRY(
            fault.checkKeys({ "resource", "rate", "action", "at" }, "fault"));
        std::string resource = fault.text("resource");
        if (resource.empty())
        {
            return failure("a fault has no resource");
        }
        if (fault.has("rate"))
        {
            double rate = 0.0;
            ROBOTIK_TRY_ASSIGN(rate, fault.number("rate", 0.0));
            p_scenario.mission.random_faults.push_back(
                { std::move(resource), Frequency(rate) });
            continue;
        }
        std::string const action = fault.text("action");
        if (action != "disable" && action != "restore")
        {
            return failure("fault on '" + resource +
                           "': action must be disable or restore");
        }
        double at = 0.0;
        ROBOTIK_TRY_ASSIGN(at, fault.number("at", 0.0));
        p_scenario.mission.faults.push_back(
            { Seconds(at), std::move(resource), action == "disable" });
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads planner literals such as (in a b).
static Result<std::vector<Literal>> readLiterals(ConfigNode const& p_node,
                                                 std::string const& p_key)
{
    std::vector<Literal> literals;
    std::string const where = "planner." + p_key;
    for (ConfigNode const& item : p_node.at(p_key).items())
    {
        if (!item.isScalar())
        {
            return failure(where + ": each item is a literal such as (in a b)");
        }
        Literal literal;
        ROBOTIK_TRY_ASSIGN(literal,
                           prefixed(where, parseLiteral(item.scalar())));
        literals.push_back(std::move(literal));
    }
    return literals;
}

// -----------------------------------------------------------------------------
//! Reads the planner block: domain file, goal and replan limits.
static Result<PlannerSpec> readPlanner(std::filesystem::path const& p_root,
                                       ConfigNode const& p_node)
{
    ROBOTIK_TRY(p_node.checkKeys({ "domain",
                                   "method",
                                   "facts",
                                   "goal",
                                   "goal_pddl",
                                   "replan",
                                   "verify",
                                   "parallel",
                                   "search",
                                   "timeout" },
                                 "planner"));
    PlannerSpec spec;
    ROBOTIK_TRY_ASSIGN(spec.domain, packageFile(p_root, p_node.text("domain")));
    if (spec.domain.empty())
    {
        return failure(
            "planner.domain is required (a PDDL file of the package)");
    }
    if (std::string const method = p_node.text("method", "search");
        method == "pabt")
    {
        spec.method = PlannerMethod::Backchaining;
    }
    else if (method != "search")
    {
        return failure("planner.method: '" + method +
                       "' is not search or pabt");
    }
    ROBOTIK_TRY_ASSIGN(spec.facts, readLiterals(p_node, "facts"));
    ROBOTIK_TRY_ASSIGN(spec.goal, readLiterals(p_node, "goal"));
    spec.goal_pddl = p_node.text("goal_pddl");
    // Neither goal: allowed with a dialog only (readScenarioSection).
    if (!spec.goal.empty() && !spec.goal_pddl.empty())
    {
        return failure(
            "planner: give a goal (list of literals) or a goal_pddl");
    }
    ConfigNode const& replan = p_node.at("replan");
    ROBOTIK_TRY(replan.checkKeys({ "max", "delay" }, "planner.replan"));
    Result<std::uint32_t> max = replan.count("max", spec.max_replans);
    if (!max)
    {
        return failure("planner.replan." + max.error());
    }
    spec.max_replans = max.value();
    double delay = 0.0;
    ROBOTIK_TRY_ASSIGN(delay,
                       replan.number("delay", spec.replan_delay.value()));
    spec.replan_delay = Seconds(delay);
    if (p_node.text("verify") == "observed")
    {
        spec.verify = true;
        spec.observed = true;
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(spec.verify, p_node.flag("verify", spec.verify));
    }
    ROBOTIK_TRY_ASSIGN(spec.parallel, p_node.flag("parallel", spec.parallel));
    spec.search = p_node.text("search", spec.search);
    double timeout = 0.0;
    ROBOTIK_TRY_ASSIGN(timeout, p_node.number("timeout", spec.timeout.value()));
    spec.timeout = Seconds(timeout);
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads the grafcet block: file, end conditions, operator inputs, events.
static Result<GrafcetSpec> readGrafcet(std::filesystem::path const& p_root,
                                       ConfigNode const& p_node)
{
    ROBOTIK_TRY(p_node.checkKeys(
        { "file", "success", "failure", "inputs", "events" }, "grafcet"));
    GrafcetSpec spec;
    ROBOTIK_TRY_ASSIGN(spec.file, packageFile(p_root, p_node.text("file")));
    if (spec.file.empty())
    {
        return failure(
            "grafcet.file is required (a .grafcet.json file of the package)");
    }
    spec.success = p_node.text("success");
    spec.failure = p_node.text("failure");
    for (auto const& [name, value] : p_node.at("inputs").entries())
    {
        double number = 0.0;
        ROBOTIK_TRY_ASSIGN(number, p_node.at("inputs").number(name, 0.0));
        spec.inputs[name] = static_cast<int>(number);
    }
    for (ConfigNode const& item : p_node.at("events").items())
    {
        ROBOTIK_TRY(item.checkKeys({ "at", "input", "value", "pulse" },
                                   "grafcet.events"));
        GrafcetSpec::Event event;
        double at = 0.0;
        ROBOTIK_TRY_ASSIGN(at, item.number("at", 0.0));
        event.at = Seconds(at);
        event.input = item.text("input");
        if (event.input.empty())
        {
            return failure("grafcet.events: an event needs an input");
        }
        double value = 1.0;
        ROBOTIK_TRY_ASSIGN(value, item.number("value", 1.0));
        event.value = static_cast<int>(value);
        ROBOTIK_TRY_ASSIGN(event.pulse, item.flag("pulse", false));
        spec.events.push_back(std::move(event));
    }
    std::ranges::stable_sort(spec.events, {}, [](GrafcetSpec::Event const& e) noexcept
                             { return e.at.value(); });
    return spec;
}

// -----------------------------------------------------------------------------
Result<ScenarioSource>
loadScenarioSource(std::filesystem::path const& p_scenario)
{
    ScenarioSource source;
    source.scenario_file =
        std::filesystem::absolute(p_scenario).lexically_normal();
    ROBOTIK_TRY_ASSIGN(source.package, packageRoot(source.scenario_file));
    ROBOTIK_TRY_ASSIGN(source.scenario, ConfigNode::load(source.scenario_file));
    ROBOTIK_TRY(source.scenario.checkKeys({ "scenario" }, p_scenario.string()));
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
    ROBOTIK_TRY(
        source.world.checkKeys({ "world" }, source.world_file.string()));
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
static Result<PhysicsFidelity> readFidelity(std::string const& p_text,
                                            std::string const& p_where)
{
    if (p_text == "abstract")
    {
        return PhysicsFidelity::Abstract;
    }
    if (p_text == "rigid")
    {
        return PhysicsFidelity::Rigid;
    }
    if (p_text == "contact")
    {
        return failure(p_where +
                       ": contact is not available yet (abstract or rigid)");
    }
    return failure(p_where + " must be abstract, rigid or contact");
}

// -----------------------------------------------------------------------------
//! Reads the backend, the fidelity and the per-entity overrides under
//! physics.
static Result<void> readPhysics(Scenario& p_scenario, ConfigNode const& p_node)
{
    if (!p_node.isMap())
    {
        return success();
    }
    ROBOTIK_TRY(p_node.checkKeys({ "backend",
                                   "metrics",
                                   "queries",
                                   "fidelity",
                                   "overrides",
                                   "locomotion" },
                                 "physics"));
    if (p_node.has("locomotion"))
    {
        std::string const locomotion = p_node.text("locomotion");
        if (locomotion == "ideal")
        {
            p_scenario.cell.physics.locomotion = LocomotionFidelity::Ideal;
        }
        else if (locomotion == "kinematic")
        {
            p_scenario.cell.physics.locomotion = LocomotionFidelity::Kinematic;
        }
        else if (locomotion == "dynamic")
        {
            p_scenario.cell.physics.locomotion = LocomotionFidelity::Dynamic;
        }
        else
        {
            return failure("physics.locomotion must be ideal, kinematic or "
                           "dynamic, not '" +
                           locomotion + "'");
        }
    }
    std::string const backend = p_node.text("backend", "mujoco");
    if (backend == "mujoco")
    {
        p_scenario.cell.physics.backend = PhysicsSpec::Backend::Mujoco;
    }
    else if (backend == "external")
    {
        p_scenario.cell.physics.backend = PhysicsSpec::Backend::External;
    }
    else
    {
        return failure("physics.backend must be mujoco or external, not '" +
                       backend + "'");
    }
    for (char const* key : { "metrics", "queries" })
    {
        if (!p_node.has(key))
        {
            continue;
        }
        if (p_scenario.cell.physics.backend != PhysicsSpec::Backend::External)
        {
            return failure(std::string("physics.") + key +
                           ": only another simulator sends them (backend: "
                           "external)");
        }
        std::vector<std::string>& names =
            std::string_view(key) == "metrics"
                ? p_scenario.cell.physics.external_metrics
                : p_scenario.cell.physics.external_queries;
        for (ConfigNode const& name : p_node.at(key).items())
        {
            if (!name.isScalar() || name.scalar().empty())
            {
                return failure(std::string("physics.") + key +
                               " is a list of names");
            }
            names.push_back(name.scalar());
        }
    }
    ROBOTIK_TRY_ASSIGN(
        p_scenario.cell.physics.fidelity,
        readFidelity(p_node.text("fidelity", "abstract"), "physics.fidelity"));
    for (auto const& [id, level] : p_node.at("overrides").entries())
    {
        if (!level.isScalar())
        {
            return failure("physics.overrides." + id + " must be a level");
        }
        PhysicsFidelity fidelity = PhysicsFidelity::Abstract;
        ROBOTIK_TRY_ASSIGN(
            fidelity, readFidelity(level.scalar(), "physics.overrides." + id));
        p_scenario.cell.physics.overrides.emplace(id, fidelity);
    }
    return success();
}

// ----------------------------------------------------------------------------
//! Reads a perception level name.
//! @param p_text "sensed", "noisy_truth" or "truth".
//! @param p_where Field, for the error message.
//! @return The level, or why the word is not one.
// ----------------------------------------------------------------------------
static Result<PerceptionFidelity>
readPerceptionLevel(std::string const& p_text, std::string const& p_where)
{
    if (p_text == "sensed")
    {
        return PerceptionFidelity::Sensed;
    }
    if (p_text == "noisy_truth")
    {
        return PerceptionFidelity::NoisyTruth;
    }
    if (p_text == "truth")
    {
        return PerceptionFidelity::Truth;
    }
    return failure(p_where + " must be sensed, noisy_truth or truth, not '" +
                   p_text + "'");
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
            "perception.blind is removed: the run is the same with or without a "
            "window. Write perception.fidelity: truth (or noisy_truth) to give "
            "the true poses, or sensed (the default) for the camera pictures, "
            "drawn by robotik-sim (--headless draws them offscreen)");
    }
    ROBOTIK_TRY(p_node.checkKeys(
        { "fidelity", "overrides", "noise", "max_age", "frame", "tracking" },
        "perception"));
    PerceptionSpec& perception = p_scenario.mission.perception;
    if (p_node.has("fidelity"))
    {
        ROBOTIK_TRY_ASSIGN(perception.fidelity,
                           readPerceptionLevel(p_node.text("fidelity"),
                                               "perception.fidelity"));
    }
    for (auto const& [id, level] : p_node.at("overrides").entries())
    {
        PerceptionFidelity fidelity = PerceptionFidelity::Sensed;
        ROBOTIK_TRY_ASSIGN(
            fidelity,
            readPerceptionLevel(level.scalar(), "perception.overrides." + id));
        perception.overrides.emplace(id, fidelity);
    }
    ConfigNode const& noise = p_node.at("noise");
    ROBOTIK_TRY(
        noise.checkKeys({ "sigma", "dropout", "range" }, "perception.noise"));
    ROBOTIK_TRY_ASSIGN(perception.noise.sigma,
                       noise.quantity("sigma", perception.noise.sigma));
    ROBOTIK_TRY_ASSIGN(perception.noise.dropout,
                       noise.number("dropout", perception.noise.dropout));
    ROBOTIK_TRY_ASSIGN(perception.noise.range,
                       noise.quantity("range", perception.noise.range));
    double max_age = 0.0;
    ROBOTIK_TRY_ASSIGN(max_age,
                       p_node.number("max_age", perception.max_age.value()));
    perception.max_age = Seconds(max_age);
    if (std::string const frame = p_node.text("frame"); frame == "world")
    {
        perception.frame = BeliefFrame::World;
    }
    else if (!frame.empty() && frame != "robot")
    {
        return failure("perception.frame must be robot or world, not '" +
                       frame + "'");
    }
    ConfigNode const& tracking = p_node.at("tracking");
    if (tracking.isMap())
    {
        ROBOTIK_TRY(tracking.checkKeys({ "range", "smallest_size" },
                                       "perception.tracking"));
        Beliefs::Tracking settings;
        ROBOTIK_TRY_ASSIGN(settings.range,
                           tracking.quantity("range", settings.range));
        ROBOTIK_TRY_ASSIGN(
            settings.smallest_size,
            tracking.number("smallest_size", settings.smallest_size));
        perception.tracking = settings;
    }
    else
    {
        bool on = false;
        ROBOTIK_TRY_ASSIGN(on, p_node.flag("tracking", false));
        if (on)
        {
            perception.tracking = Beliefs::Tracking{};
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Loads the files of @c story.imports: x.story.yaml files of the package.
static Result<std::vector<StoryImport>>
storyImports(std::filesystem::path const& p_root, ConfigNode const& p_node)
{
    std::vector<StoryImport> imports;
    if (!p_node.isNull() && !p_node.isSequence())
    {
        return failure("story.imports must be a list of x.story.yaml files");
    }
    for (ConfigNode const& item : p_node.items())
    {
        std::filesystem::path path;
        ROBOTIK_TRY_ASSIGN(path, packageFile(p_root, item.scalar()));
        if (fileRole(path) != FileRole::Story)
        {
            return failure("story.imports: '" + item.scalar() +
                           "' is not a x.story.yaml file");
        }
        ConfigNode node;
        ROBOTIK_TRY_ASSIGN(node, ConfigNode::load(path));
        imports.push_back({ item.scalar(), std::move(node) });
    }
    return imports;
}

// -----------------------------------------------------------------------------
//! Reads the scenario section itself (not its world).
static Result<void> readScenarioSection(Scenario& p_scenario,
                                        ConfigNode const& p_node,
                                        std::filesystem::path const& p_root)
{
    Scenario& scenario = p_scenario;
    ConfigNode const& node = p_node;
    ROBOTIK_TRY(node.checkKeys({ "id",
                                 "description",
                                 "seed",
                                 "world",
                                 "controller",
                                 "trajectories",
                                 "faults",
                                 "perception",
                                 "localization",
                                 "hearing",
                                 "dialog",
                                 "clock",
                                 "physics",
                                 "timeout",
                                 "stop_when",
                                 "story",
                                 "parameters",
                                 "inputs",
                                 "constraints",
                                 "assertions" },
                               "scenario"));
    scenario.mission.id = node.text("id");
    if (scenario.mission.id.empty())
    {
        return failure("scenario.id is required");
    }
    scenario.description = node.text("description");
    double seed = 0.0;
    ROBOTIK_TRY_ASSIGN(seed, node.number("seed", 0.0));
    scenario.mission.seed = static_cast<std::uint64_t>(seed);
    ConfigNode const& controller = node.at("controller");
    ROBOTIK_TRY(
        controller.checkKeys({ "behavior_tree", "planner", "grafcet", "decision_period" },
                             "controller"));
    ROBOTIK_TRY_ASSIGN(scenario.mission.controller.decision_period,
                       controller.quantity("decision_period", Seconds(0.0)));
    if (!(scenario.mission.controller.decision_period.value() >= 0.0) ||
        !std::isfinite(scenario.mission.controller.decision_period.value()))
    {
        return failure("controller.decision_period must be zero or a positive time (s)");
    }
    ROBOTIK_TRY_ASSIGN(scenario.mission.controller.behavior_tree,
                       packageFile(p_root, controller.text("behavior_tree")));
    if (controller.has("planner"))
    {
        if (!scenario.mission.controller.behavior_tree.empty())
        {
            return failure(
                "controller: give a behavior_tree or a planner, not both");
        }
        ROBOTIK_TRY_ASSIGN(scenario.mission.controller.planner,
                           readPlanner(p_root, controller.at("planner")));
        PlannerSpec const& planner = *scenario.mission.controller.planner;
        if (planner.goal.empty() && planner.goal_pddl.empty() &&
            !node.has("dialog"))
        {
            return failure("planner: give a goal (list of literals) or a "
                           "goal_pddl, or a dialog: that asks for goals");
        }
    }
    if (node.has("dialog"))
    {
        ROBOTIK_TRY_ASSIGN(scenario.mission.dialog,
                           readDialog(p_root, node.at("dialog")));
    }
    if (controller.has("grafcet"))
    {
        if (!scenario.mission.controller.behavior_tree.empty() ||
            scenario.mission.controller.planner)
        {
            return failure("controller: give one of behavior_tree, planner "
                           "or grafcet");
        }
        ROBOTIK_TRY_ASSIGN(scenario.mission.controller.grafcet,
                           readGrafcet(p_root, controller.at("grafcet")));
    }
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
    ROBOTIK_TRY(readFaults(scenario, node.at("faults")));
    ROBOTIK_TRY(readPerception(scenario, node.at("perception")));
    ROBOTIK_TRY(readPhysics(scenario, node.at("physics")));
    if (std::string const localization = node.text("localization");
        localization == "plugin")
    {
        scenario.mission.localization = LocalizationFidelity::Plugin;
    }
    else if (!localization.empty() && localization != "truth")
    {
        return failure("localization must be truth or plugin, not '" +
                       localization + "'");
    }
    ConfigNode const& clock = node.at("clock");
    ROBOTIK_TRY(clock.checkKeys({ "time_of_day", "offset" }, "clock"));
    if (clock.has("time_of_day"))
    {
        Result<Seconds> const hour = parseTimeOfDay(clock.text("time_of_day"));
        if (!hour)
        {
            return failure("clock.time_of_day: " + hour.error());
        }
        Seconds offset{ 0.0 };
        ROBOTIK_TRY_ASSIGN(offset, clock.quantity("offset", Seconds(0.0)));
        scenario.mission.start_of_day = hour.value() + offset;
    }
    else if (clock.has("offset"))
    {
        return failure("clock.offset moves a time_of_day: give one");
    }
    ConfigNode const& hearing = node.at("hearing");
    ROBOTIK_TRY(hearing.checkKeys({ "fidelity" }, "hearing"));
    if (std::string const level = hearing.text("fidelity"); level == "meaning")
    {
        scenario.mission.hearing = HearingFidelity::Meaning;
    }
    else if (!level.empty() && level != "text")
    {
        return failure("hearing.fidelity must be text or meaning, not '" +
                       level + "'");
    }
    // A dialog played by user: lines ends by itself (DialogDone); a safety
    // timeout still stops a robot that never becomes idle.
    double const fallback = (scenario.mission.dialog &&
                             !scenario.mission.dialog->user.empty())
                                ? DIALOG_TIMEOUT_S
                                : 0.0;
    double timeout = 0.0;
    ROBOTIK_TRY_ASSIGN(timeout, node.number("timeout", fallback));
    scenario.timeout = Seconds(timeout);
    scenario.stop_when = node.text("stop_when");
    std::vector<StoryImport> imports;
    ROBOTIK_TRY_ASSIGN(imports,
                       storyImports(p_root, node.at("story").at("imports")));
    ROBOTIK_TRY_ASSIGN(scenario.mission.story,
                       readStory(node.at("story"), imports));
    scenario.mission.parameters = node.at("parameters");
    ROBOTIK_TRY_ASSIGN(scenario.assertions,
                       readAssertions(node.at("assertions")));
    return success();
}

// -----------------------------------------------------------------------------
//! A number as a file writes it: @c 0.1, @c 1200.
static std::string formatNumber(double p_value)
{
    std::ostringstream text;
    text << p_value;
    return text.str();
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
    ROBOTIK_TRY(p_node.checkKeys(
        { "one_of", "range", "step", "uniform", "normal", "default" }, where));
    int const kinds = static_cast<int>(p_node.has("one_of")) +
                      static_cast<int>(p_node.has("range")) +
                      static_cast<int>(p_node.has("uniform")) +
                      static_cast<int>(p_node.has("normal"));
    if (kinds != 1)
    {
        return failure(where + " takes one of one_of, range, uniform, normal");
    }
    ScenarioInput input;
    input.name = p_name;
    if (p_node.has("one_of"))
    {
        input.kind = ScenarioInput::Kind::OneOf;
        for (ConfigNode const& item : p_node.at("one_of").items())
        {
            if (!item.isScalar())
            {
                return failure(where +
                               ".one_of: each value is a text or a number");
            }
            input.choices.push_back(item.scalar());
        }
        if (input.choices.empty())
        {
            return failure(where + ".one_of takes a list of values");
        }
        input.fallback = input.choices.front();
    }
    else if (p_node.has("range"))
    {
        input.kind = ScenarioInput::Kind::Range;
        std::pair<double, double> bounds;
        ROBOTIK_TRY_ASSIGN(bounds,
                           readBounds(p_node.at("range"), where + ".range"));
        std::tie(input.min, input.max) = bounds;
        ROBOTIK_TRY_ASSIGN(input.step, p_node.number("step", 0.0));
        if (input.step < 0.0)
        {
            return failure(where + ".step is not negative");
        }
        input.fallback = p_node.at("range").items()[0].scalar();
    }
    else if (p_node.has("uniform"))
    {
        input.kind = ScenarioInput::Kind::Uniform;
        std::pair<double, double> bounds;
        ROBOTIK_TRY_ASSIGN(
            bounds, readBounds(p_node.at("uniform"), where + ".uniform"));
        std::tie(input.min, input.max) = bounds;
        input.fallback = formatNumber((input.min + input.max) / 2.0);
    }
    else
    {
        input.kind = ScenarioInput::Kind::Normal;
        ConfigNode const& normal = p_node.at("normal");
        ROBOTIK_TRY(normal.checkKeys({ "mean", "sigma" }, where + ".normal"));
        ROBOTIK_TRY_ASSIGN(input.mean, normal.number("mean", 0.0));
        ROBOTIK_TRY_ASSIGN(input.sigma, normal.number("sigma", 0.0));
        if (input.sigma < 0.0)
        {
            return failure(where + ".normal.sigma is not negative");
        }
        input.fallback =
            normal.text("mean").empty() ? "0" : normal.text("mean");
    }
    if (p_node.has("default"))
    {
        input.fallback = p_node.text("default");
    }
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
            std::string known;
            for (std::string const& choice : p_input.choices)
            {
                known += (known.empty() ? "" : ", ") + choice;
            }
            return failure(where + ": not one of " + known);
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
        ScenarioInput input;
        ROBOTIK_TRY_ASSIGN(input, readInput(name, node));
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
        if (std::ranges::none_of(p_inputs,
                                 [&](ScenarioInput const& p_input) noexcept
                                 { return p_input.name == name; }))
        {
            std::string known;
            for (ScenarioInput const& input : p_inputs)
            {
                known += (known.empty() ? "" : ", ") + input.name;
            }
            return failure("the scenario has no input '" + name + "' (known: " +
                           (known.empty() ? std::string("none") : known) + ")");
        }
    }
    InputValues values;
    for (ScenarioInput const& input : p_inputs)
    {
        auto const given = p_given.find(input.name);
        std::string const& text =
            given != p_given.end() ? given->second : input.fallback;
        InputValue value;
        ROBOTIK_TRY_ASSIGN(value, inputValue(input, text));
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
        Condition condition;
        ROBOTIK_TRY_ASSIGN(
            condition,
            prefixed("constraint '" + p_constraints[i] + "'",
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
    std::size_t broken = 0U;
    ROBOTIK_TRY_ASSIGN(broken, brokenConstraint(p_constraints, p_values));
    if (broken == p_constraints.size())
    {
        return success();
    }
    std::string values;
    for (auto const& [name, value] : p_values)
    {
        values += (values.empty() ? "" : ", ") + name + "=" + value.text;
    }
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
    ROBOTIK_TRY(prefixed(where,
                         readInputs(scenario,
                                    p_source.scenario.at("scenario"),
                                    p_source.inputs)));
    ConfigNode scenario_root;
    ROBOTIK_TRY_ASSIGN(
        scenario_root,
        prefixed(where,
                 withInputs(p_source.scenario, scenario.mission.inputs)));
    // The model chosen by the host replaces the one of the dialog.
    if (!p_source.llm.empty() && scenario_root.at("scenario").has("dialog"))
    {
        ROBOTIK_TRY(scenario_root.set("scenario.dialog.model",
                                      ConfigNode(p_source.llm)));
    }
    ConfigNode world_root;
    ROBOTIK_TRY_ASSIGN(
        world_root,
        prefixed(p_source.world_file.string(),
                 withInputs(p_source.world, scenario.mission.inputs)));
    ROBOTIK_TRY(prefixed(
        where,
        readScenarioSection(scenario, scenario_root.at("scenario"), root)));

    ConfigNode const& world = world_root.at("world");
    if (!world.isMap())
    {
        return failure(p_source.world_file.string() + ": no 'world:' section");
    }
    // The world file gives the entities; the scenario file chose the
    // physics fidelity and the packs: keep them.
    CellDesc cell;
    ROBOTIK_TRY_ASSIGN(cell,
                       prefixed(p_source.world_file.string(),
                                readWorld(world, root, p_assets)));
    cell.physics = std::move(scenario.cell.physics);
    cell.assets = std::move(scenario.cell.assets);
    scenario.cell = std::move(cell);
    for (auto const& [name, file] :
         scenario_root.at("scenario").at("trajectories").entries())
    {
        std::filesystem::path path;
        ROBOTIK_TRY_ASSIGN(path, packageFile(root, file.scalar()));
        Trajectory trajectory;
        ROBOTIK_TRY_ASSIGN(trajectory, loadTrajectory(path, scenario.cell));
        scenario.mission.trajectories.emplace(name, std::move(trajectory));
    }
    ROBOTIK_TRY(prefixed(where, validate(scenario.cell, scenario.mission)));
    return scenario;
}

} // namespace robotik
