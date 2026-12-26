// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MissionFile.hpp"

#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Reads the literals of a key, such as (in a b): a list, or one alone.
static Result<std::vector<Literal>> readLiterals(ConfigNode const& p_node,
                                                 std::string const& p_section,
                                                 std::string const& p_key,
                                                 bool p_pattern = false)
{
    std::vector<Literal> literals;
    std::string const where = p_section + "." + p_key;
    ConfigNode const& given = p_node.at(p_key);
    std::vector<ConfigNode> const items =
        given.isScalar() ? std::vector<ConfigNode>{ given } : given.items();
    for (ConfigNode const& item : items)
    {
        if (!item.isScalar())
        {
            return failure(where + ": each item is a literal such as (in a b)");
        }
        Result<Literal> literal = p_pattern ? parsePattern(item.scalar())
                                            : parseLiteral(item.scalar());
        if (!literal)
        {
            return failure(where + ": " + literal.error());
        }
        literals.push_back(literal.take());
    }
    return literals;
}

// -----------------------------------------------------------------------------
Result<KnowledgeSpec> readKnowledge(std::filesystem::path const& p_root,
                                    ConfigNode const& p_node,
                                    std::string const& p_section)
{
    KnowledgeSpec spec;
    ROBOTIK_TRY_ASSIGN(spec.domain, packageFile(p_root, p_node.text("domain")));
    if (spec.domain.empty())
    {
        return failure(p_section +
                       ".domain is required (a PDDL file of the package)");
    }
    ROBOTIK_TRY_ASSIGN(spec.facts, readLiterals(p_node, p_section, "facts"));
    ConfigNode const& rules = p_node.at("rules");
    for (ConfigNode const& item :
         rules.isScalar() ? std::vector<ConfigNode>{ rules } : rules.items())
    {
        if (!item.isScalar())
        {
            return failure(p_section +
                           ".rules: a file of rules, or a list of them");
        }
        std::filesystem::path file;
        ROBOTIK_TRY_ASSIGN(file, packageFile(p_root, item.scalar()));
        spec.rules.push_back(std::move(file));
    }
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads how the planner searches. The keys of the knowledge and of the goal
//! may stand beside, in the same section.
static Result<PlannerSpec> readSearch(ConfigNode const& p_node)
{
    ROBOTIK_TRY(p_node.checkKeys({ "domain",
                                   "method",
                                   "facts",
                                   "rules",
                                   "goal",
                                   "goal_pddl",
                                   "replan",
                                   "verify",
                                   "parallel",
                                   "search",
                                   "timeout",
                                   "latency",
                                   "background" },
                                 "planner"));
    PlannerSpec spec;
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
    ROBOTIK_TRY_ASSIGN(spec.latency, p_node.quantity("latency", spec.latency));
    if (!(spec.latency.value() >= 0.0) || !std::isfinite(spec.latency.value()))
    {
        return failure("planner.latency must be zero or a positive time (s)");
    }
    ROBOTIK_TRY_ASSIGN(spec.background,
                       p_node.flag("background", spec.background));
    return spec;
}

// -----------------------------------------------------------------------------
Result<void> readPlanner(MissionSpec& p_spec,
                         std::filesystem::path const& p_root,
                         ConfigNode const& p_node)
{
    ROBOTIK_TRY_ASSIGN(p_spec.planner, readSearch(p_node));
    ROBOTIK_TRY_ASSIGN(p_spec.knowledge,
                       readKnowledge(p_root, p_node, "planner"));
    Goal& goal = p_spec.role.goals;
    ROBOTIK_TRY_ASSIGN(goal.literals, readLiterals(p_node, "planner", "goal"));
    goal.pddl = p_node.text("goal_pddl");
    if (!goal.literals.empty() && !goal.pddl.empty())
    {
        return failure(
            "planner: give a goal (list of literals) or a goal_pddl");
    }
    if (isEmpty(goal) && !p_spec.dialog)
    {
        return failure("planner: give a goal (list of literals) or a "
                       "goal_pddl, or a dialog: that asks for goals");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads the grafcet block: file, end conditions, operator inputs, events.
Result<GrafcetSpec> readGrafcet(std::filesystem::path const& p_root,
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
    std::ranges::stable_sort(spec.events,
                             {},
                             [](GrafcetSpec::Event const& e) noexcept
                             { return e.at.value(); });
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads the known ways to reach the goals of a role.
static Result<std::vector<Recipe>>
readRecipes(std::filesystem::path const& p_root, ConfigNode const& p_node)
{
    std::vector<Recipe> recipes;
    for (ConfigNode const& item : p_node.items())
    {
        ROBOTIK_TRY(item.checkKeys({ "achieves",
                                     "when",
                                     "behavior_tree",
                                     "grafcet",
                                     "exclusive",
                                     "timeout" },
                                   "mission.recipes"));
        std::vector<Literal> goal;
        ROBOTIK_TRY_ASSIGN(
            goal, readLiterals(item, "mission.recipes", "achieves", true));
        if (goal.size() != 1U)
        {
            return failure("mission.recipes: each one achieves one literal, "
                           "such as achieves: (in ?cube box)");
        }
        std::string const where =
            "mission.recipes: " + toString(goal.front()) + ": ";
        Recipe recipe;
        recipe.achieves = goal.front();
        ROBOTIK_TRY_ASSIGN(recipe.when,
                           readLiterals(item, "mission.recipes", "when", true));
        if (item.has("behavior_tree") == item.has("grafcet"))
        {
            return failure(where + "give a behavior_tree or a grafcet");
        }
        ROBOTIK_TRY_ASSIGN(recipe.behavior_tree,
                           packageFile(p_root, item.text("behavior_tree")));
        if (item.has("grafcet"))
        {
            ROBOTIK_TRY_ASSIGN(recipe.grafcet,
                               readGrafcet(p_root, item.at("grafcet")));
        }
        ROBOTIK_TRY_ASSIGN(recipe.exclusive, item.flag("exclusive", false));
        ROBOTIK_TRY_ASSIGN(recipe.timeout,
                           item.quantity("timeout", recipe.timeout));
        if (!(recipe.timeout.value() > 0.0))
        {
            return failure(where + "timeout must be a positive time (s)");
        }
        recipes.push_back(std::move(recipe));
    }
    return recipes;
}

// -----------------------------------------------------------------------------
//! The section, read in its file when the scenario gives a path.
static Result<ConfigNode> missionNode(std::filesystem::path const& p_root,
                                      ConfigNode const& p_node)
{
    if (p_node.isMap())
    {
        return p_node;
    }
    std::filesystem::path file;
    if (p_node.isScalar())
    {
        ROBOTIK_TRY_ASSIGN(file, packageFile(p_root, p_node.scalar()));
    }
    if (file.empty() || fileRole(file) != FileRole::Mission)
    {
        return failure("mission: takes a section, or the path of a "
                       "x.mission.yaml file");
    }
    ConfigNode root;
    ROBOTIK_TRY_ASSIGN(root, ConfigNode::load(file));
    ROBOTIK_TRY(root.checkKeys({ "mission" }, file.string()));
    if (!root.at("mission").isMap())
    {
        return failure(file.string() + ": no 'mission:' section");
    }
    return root.at("mission");
}

// -----------------------------------------------------------------------------
Result<void> readMission(MissionSpec& p_spec,
                         std::filesystem::path const& p_root,
                         ConfigNode const& p_node,
                         ConfigNode const& p_dialog)
{
    ConfigNode node;
    ROBOTIK_TRY_ASSIGN(node, missionNode(p_root, p_node));
    ROBOTIK_TRY(node.checkKeys({ "role",
                                 "domain",
                                 "facts",
                                 "rules",
                                 "goals",
                                 "serve",
                                 "keep",
                                 "retry",
                                 "rest",
                                 "recipes",
                                 "patience",
                                 "planning" },
                               "mission"));
    RoleSpec role;
    ROBOTIK_TRY_ASSIGN(role.goals.literals,
                       readLiterals(node, "mission", "goals"));
    ROBOTIK_TRY_ASSIGN(role.serve,
                       readLiterals(node, "mission", "serve", true));
    ROBOTIK_TRY_ASSIGN(role.keep, readLiterals(node, "mission", "keep", true));
    ROBOTIK_TRY_ASSIGN(role.retry, node.quantity("retry", role.retry));
    if (!(role.retry.value() >= 0.0))
    {
        return failure("mission.retry must be zero or a positive time (s)");
    }
    ROBOTIK_TRY_ASSIGN(role.rest, readLiterals(node, "mission", "rest"));
    ROBOTIK_TRY_ASSIGN(role.recipes, readRecipes(p_root, node.at("recipes")));
    ROBOTIK_TRY_ASSIGN(role.patience, node.quantity("patience", role.patience));
    if (!(role.patience.value() > 0.0))
    {
        return failure("mission.patience must be a positive time (s)");
    }
    // The words of the robot are beside its role. The older place is
    // planning:, now for the settings of the planner.
    ConfigNode const& planning = node.at("planning");
    if (node.has("domain") && planning.has("domain"))
    {
        return failure("mission: write the domain once, in mission.domain");
    }
    ROBOTIK_TRY_ASSIGN(p_spec.knowledge,
                       planning.has("domain")
                           ? readKnowledge(p_root, planning, "mission.planning")
                           : readKnowledge(p_root, node, "mission"));
    ROBOTIK_TRY_ASSIGN(p_spec.planner, readSearch(planning));
    if (planning.has("goal") || planning.has("goal_pddl"))
    {
        return failure("mission.planning takes no goal: write it in "
                       "mission.goals, serve or rest");
    }
    if (isEmpty(role.goals) && role.keep.empty() && role.rest.empty() &&
        !p_spec.dialog)
    {
        return failure("mission: nothing to do: give goals:, keep:, rest:, or "
                       "a dialog: so that a person can ask");
    }
    if (std::string const who = node.text("role"); p_spec.dialog)
    {
        DialogSpec& dialog = *p_spec.dialog;
        if (!who.empty() && !dialog.system.empty())
        {
            return failure("mission.role and dialog.system say the same "
                           "thing: keep mission.role");
        }
        if (!who.empty())
        {
            dialog.system = who;
        }
        if (!p_dialog.has("on_busy"))
        {
            dialog.on_busy = DialogSpec::OnBusy::Queue;
        }
        if (!p_dialog.has("narrate"))
        {
            dialog.narrate = true;
        }
    }
    p_spec.role = std::move(role);
    return success();
}

} // namespace robotik
