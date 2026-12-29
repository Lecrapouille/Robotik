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
Result<void> readFault(ConfigNode const& p_node,
                       std::string const& p_where,
                       std::vector<Fault>& p_faults,
                       std::vector<RandomFault>& p_random)
{
    std::string resource;
    std::optional<Frequency> rate;
    Seconds at(0.0);
    bool disable = true;
    ROBOTIK_TRY(p_node.read(
        p_where,
        { { "resource", resource },
          { "rate", rate },
          { "action", disable, { { "disable", true }, { "restore", false } } },
          { "at", at } }));
    if (resource.empty())
    {
        return failure(p_where + ": a fault needs a resource");
    }
    if (rate)
    {
        p_random.push_back({ std::move(resource), *rate });
    }
    else
    {
        p_faults.push_back({ at, std::move(resource), disable });
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @return The items of a list, or the node itself when it is one value.
static std::vector<ConfigNode> itemsOf(ConfigNode const& p_node)
{
    return p_node.isScalar() ? std::vector<ConfigNode>{ p_node }
                             : p_node.items();
}

// -----------------------------------------------------------------------------
//! Reads literals, such as (in a b): a list, or one alone.
//! @tparam Parse Reads one: @c parseLiteral, or @c parsePattern for the ones
//!   with variables, (in ?object b).
template <auto Parse>
static Result<std::vector<Literal>> literalsOf(ConfigNode const& p_node)
{
    std::vector<Literal> values;
    for (ConfigNode const& item : itemsOf(p_node))
    {
        ROBOTIK_TRY_LET(literal, Parse(item.scalar()));
        values.push_back(std::move(literal));
    }
    return values;
}

// -----------------------------------------------------------------------------
//! Reads a goal: a list of literals, or one alone. A variable, or an
//! @c exists, leaves the choice of an object to the planner.
static Result<Goal> goalOf(ConfigNode const& p_node)
{
    std::vector<std::string> texts;
    for (ConfigNode const& item : itemsOf(p_node))
    {
        texts.push_back(item.scalar());
    }
    return parseGoal(texts);
}

// -----------------------------------------------------------------------------
Result<KnowledgeSpec> readKnowledge(std::filesystem::path const& p_root,
                                    ConfigNode const& p_node,
                                    std::string const& p_section)
{
    KnowledgeSpec spec;
    ROBOTIK_TRY(within(p_section,
                       p_node.get({ "domain", spec.domain, fileOf(p_root) })));
    if (spec.domain.empty())
    {
        return failure(p_section +
                       ".domain is required (a PDDL file of the package)");
    }
    ROBOTIK_TRY(
        within(p_section,
               p_node.get({ "facts", spec.facts, literalsOf<parseLiteral> })));
    for (ConfigNode const& item : itemsOf(p_node.at("rules")))
    {
        ROBOTIK_TRY_LET(file, packageFile(p_root, item.scalar()));
        if (file.empty())
        {
            return failure(p_section +
                           ".rules: a file of rules, or a list of them");
        }
        spec.rules.push_back(std::move(file));
    }
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads how the planner searches. The keys of the knowledge and of the goal
//! may stand beside, in the same section.
static Result<PlannerSpec> readSearch(ConfigNode const& p_node)
{
    if (p_node.has("goal_pddl"))
    {
        return failure("goal_pddl is now goal: it also reads (exists (?c - "
                       "cup) ...); for another formula, write a :derived rule "
                       "in the domain and name it in goal");
    }
    PlannerSpec spec;
    spec.observed = p_node.text("verify") == "observed";
    ROBOTIK_TRY(p_node.read("planner",
                            { "domain",
                              { "method",
                                spec.method,
                                { { "search", PlannerMethod::Search },
                                  { "pabt", PlannerMethod::Backchaining } } },
                              "facts",
                              "rules",
                              "goal",
                              "replan",
                              "verify",
                              { "parallel", spec.parallel },
                              { "search", spec.search },
                              { "timeout", spec.timeout },
                              { "latency", spec.latency },
                              { "background", spec.background } }));
    ROBOTIK_TRY(p_node.at("replan").read(
        "planner.replan",
        { { "max", spec.max_replans }, { "delay", spec.replan_delay } }));
    if (spec.observed)
    {
        spec.verify = true;
    }
    else
    {
        ROBOTIK_TRY(within("planner", p_node.get({ "verify", spec.verify })));
    }
    if (!(spec.latency.value() >= 0.0) || !std::isfinite(spec.latency.value()))
    {
        return failure("planner.latency must be zero or a positive time (s)");
    }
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
    ROBOTIK_TRY(within("planner", p_node.get({ "goal", goal, goalOf })));
    if (isEmpty(goal) && !p_spec.dialog)
    {
        return failure("planner: give a goal, or a dialog: that asks for "
                       "goals");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads an operator input of a GRAFCET, at a time.
static Result<GrafcetSpec::Event> readInputEvent(ConfigNode const& p_node)
{
    GrafcetSpec::Event event;
    double value = 1.0;
    ROBOTIK_TRY(p_node.read("grafcet.events",
                            { { "at", event.at },
                              { "input", event.input },
                              { "value", value },
                              { "pulse", event.pulse } }));
    if (event.input.empty())
    {
        return failure("grafcet.events: an event needs an input");
    }
    event.value = static_cast<int>(value);
    return event;
}

// -----------------------------------------------------------------------------
Result<GrafcetSpec> readGrafcet(std::filesystem::path const& p_root,
                                ConfigNode const& p_node)
{
    GrafcetSpec spec;
    ROBOTIK_TRY(
        p_node.read("grafcet",
                    { { "file", spec.file, fileOf(p_root) },
                      { "success", spec.success },
                      { "failure", spec.failure },
                      "inputs",
                      { "events", spec.events, each(readInputEvent) } }));
    if (spec.file.empty())
    {
        return failure(
            "grafcet.file is required (a .grafcet.json file of the package)");
    }
    for (auto const& [name, value] : p_node.at("inputs").entries())
    {
        ROBOTIK_TRY_LET(number, p_node.at("inputs").number(name, 0.0));
        spec.inputs[name] = static_cast<int>(number);
    }
    std::ranges::stable_sort(spec.events,
                             {},
                             [](GrafcetSpec::Event const& e) noexcept
                             { return e.at.value(); });
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads one known way to reach a goal of a role.
static Result<Recipe> readRecipe(std::filesystem::path const& p_root,
                                 ConfigNode const& p_node)
{
    static constexpr char const* WHERE = "mission.recipes";
    Recipe recipe;
    std::vector<Literal> goal;
    ROBOTIK_TRY(
        p_node.read(WHERE,
                    { { "achieves", goal, literalsOf<parsePattern> },
                      { "when", recipe.when, literalsOf<parsePattern> },
                      { "behavior_tree", recipe.behavior_tree, fileOf(p_root) },
                      { "grafcet",
                        recipe.grafcet,
                        [&](ConfigNode const& p_grafcet)
                        { return readGrafcet(p_root, p_grafcet); } },
                      { "exclusive", recipe.exclusive },
                      { "timeout", recipe.timeout } }));
    if (goal.size() != 1U)
    {
        return failure("mission.recipes: each one achieves one literal, "
                       "such as achieves: (in ?cube box)");
    }
    recipe.achieves = goal.front();
    std::string const where =
        std::string(WHERE) + ": " + toString(goal.front()) + ": ";
    if (p_node.has("behavior_tree") == p_node.has("grafcet"))
    {
        return failure(where + "give a behavior_tree or a grafcet");
    }
    if (!(recipe.timeout.value() > 0.0))
    {
        return failure(where + "timeout must be a positive time (s)");
    }
    return recipe;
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
    return ConfigNode::loadSection(file, "mission");
}

// -----------------------------------------------------------------------------
Result<void> readMission(MissionSpec& p_spec,
                         std::filesystem::path const& p_root,
                         ConfigNode const& p_node,
                         ConfigNode const& p_dialog)
{
    ROBOTIK_TRY_LET(node, missionNode(p_root, p_node));
    RoleSpec role;
    ROBOTIK_TRY(node.read("mission",
                          { "role",
                            "domain",
                            "facts",
                            "rules",
                            { "goals", role.goals, goalOf },
                            { "serve", role.serve, literalsOf<parsePattern> },
                            { "keep", role.keep, literalsOf<parsePattern> },
                            { "retry", role.retry },
                            { "rest", role.rest, literalsOf<parseLiteral> },
                            { "recipes",
                              role.recipes,
                              each([&](ConfigNode const& p_recipe)
                                   { return readRecipe(p_root, p_recipe); }) },
                            { "patience", role.patience },
                            "planning" }));
    if (!(role.retry.value() >= 0.0))
    {
        return failure("mission.retry must be zero or a positive time (s)");
    }
    if (!(role.patience.value() > 0.0))
    {
        return failure("mission.patience must be a positive time (s)");
    }
    // The words of the robot are beside its role. The older place is
    // planning:, now for the settings of the planner. One place for all of
    // them: a list left in the other one would be forgotten without a word.
    ConfigNode const& planning = node.at("planning");
    auto const speaks = [](ConfigNode const& p_place)
    {
        return p_place.has("domain") || p_place.has("facts") ||
               p_place.has("rules");
    };
    if (speaks(node) && speaks(planning))
    {
        return failure("mission: write domain, facts and rules beside the "
                       "role, not in planning");
    }
    ROBOTIK_TRY_ASSIGN(p_spec.knowledge,
                       speaks(planning)
                           ? readKnowledge(p_root, planning, "mission.planning")
                           : readKnowledge(p_root, node, "mission"));
    ROBOTIK_TRY_ASSIGN(p_spec.planner, readSearch(planning));
    if (planning.has("goal"))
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
