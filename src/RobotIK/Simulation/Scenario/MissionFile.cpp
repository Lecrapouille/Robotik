// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MissionFile.hpp"

#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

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
Result<PlannerSpec> readPlanner(std::filesystem::path const& p_root,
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
                                   "timeout",
                                   "latency",
                                   "background" },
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
    ROBOTIK_TRY_ASSIGN(spec.facts, readLiterals(p_node, "planner", "facts"));
    ROBOTIK_TRY_ASSIGN(spec.goal, readLiterals(p_node, "planner", "goal"));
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
    ROBOTIK_TRY(node.checkKeys(
        { "role", "goals", "serve", "rest", "patience", "planning" },
        "mission"));
    RoleSpec role;
    ROBOTIK_TRY_ASSIGN(role.goals, readLiterals(node, "mission", "goals"));
    ROBOTIK_TRY_ASSIGN(role.serve,
                       readLiterals(node, "mission", "serve", true));
    ROBOTIK_TRY_ASSIGN(role.rest, readLiterals(node, "mission", "rest"));
    ROBOTIK_TRY_ASSIGN(role.patience, node.quantity("patience", role.patience));
    if (!(role.patience.value() > 0.0))
    {
        return failure("mission.patience must be a positive time (s)");
    }
    if (!node.has("planning"))
    {
        return failure("mission.planning is required: { domain: "
                       "x.domain.pddl }");
    }
    PlannerSpec planner;
    ROBOTIK_TRY_ASSIGN(planner, readPlanner(p_root, node.at("planning")));
    if (!planner.goal.empty() || !planner.goal_pddl.empty())
    {
        return failure("mission.planning takes no goal: write it in "
                       "mission.goals, serve or rest");
    }
    if (role.goals.empty() && role.rest.empty() && !p_spec.dialog)
    {
        return failure("mission: nothing to do: give goals:, rest:, or a "
                       "dialog: so that a person can ask");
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
    p_spec.controller.planner = std::move(planner);
    p_spec.role = std::move(role);
    return success();
}

} // namespace robotik
