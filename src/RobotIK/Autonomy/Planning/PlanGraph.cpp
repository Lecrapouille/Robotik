// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/PlanGraph.hpp"

#include <algorithm>
#include <tuple>

namespace robotik
{

// -----------------------------------------------------------------------------
//! An argument that matches anything: a free variable, or a nested
//! term the schema does not read.
static bool wildcard(std::string const& p_arg)
{
    return p_arg.empty() || p_arg.front() == '?';
}

// -----------------------------------------------------------------------------
//! Two atoms may be the same ground atom.
static bool unify(Atom const& p_a, Atom const& p_b)
{
    if (p_a.predicate != p_b.predicate || p_a.args.size() != p_b.args.size())
    {
        return false;
    }
    for (std::size_t i = 0U; i < p_a.args.size(); ++i)
    {
        if (!wildcard(p_a.args[i]) && !wildcard(p_b.args[i]) &&
            p_a.args[i] != p_b.args[i])
        {
            return false;
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Some atom of @p_a may be some atom of @p_b.
static bool overlap(std::vector<Atom> const& p_a, std::vector<Atom> const& p_b)
{
    return std::ranges::any_of(
        p_a,
        [&](Atom const& p_x)
        {
            return std::ranges::any_of(
                p_b, [&](Atom const& p_y) noexcept { return unify(p_x, p_y); });
        });
}

// -----------------------------------------------------------------------------
//! One event reads what the other changes, or both change it.
static bool interfere(ActionSchema::Phase const& p_a,
                      ActionSchema::Phase const& p_b)
{
    return overlap(p_a.writes, p_b.reads) || overlap(p_b.writes, p_a.reads) ||
           overlap(p_a.writes, p_b.writes);
}

// -----------------------------------------------------------------------------
//! Both need a resource, and one of them alone.
static bool contend(std::vector<ResourceRequirement> const& p_a,
                    std::vector<ResourceRequirement> const& p_b)
{
    for (ResourceRequirement const& x : p_a)
    {
        for (ResourceRequirement const& y : p_b)
        {
            if (x.id == y.id && (x.access == Access::Exclusive ||
                                 y.access == Access::Exclusive))
            {
                return true;
            }
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
//! Two plain actions that cannot overlap: one changes what the other reads.
static bool exclude(StepFootprint const& p_a, StepFootprint const& p_b)
{
    return !p_a.durative && !p_b.durative &&
           (interfere(p_a.start, p_b.start) || interfere(p_a.start, p_b.end) ||
            interfere(p_a.end, p_b.start) || interfere(p_a.end, p_b.end));
}

// ----------------------------------------------------------------------------
StepFootprint footprint(ActionSchema const& p_action,
                        GroundAction const& p_step)
{
    auto ground = [&](std::vector<Atom> const& p_atoms)
    {
        std::vector<Atom> result;
        for (Atom const& atom : p_atoms)
        {
            Atom grounded{ atom.predicate, {} };
            for (std::string const& arg : atom.args)
            {
                auto const found = std::ranges::find_if(
                    p_action.parameters,
                    [&](Parameter const& p_parameter)
                    { return "?" + p_parameter.name == arg; });
                std::size_t const index = static_cast<std::size_t>(
                    found - p_action.parameters.begin());
                grounded.args.push_back(index < p_step.args.size()
                                            ? lowerCase(p_step.args[index])
                                            : lowerCase(arg));
            }
            result.push_back(std::move(grounded));
        }
        return result;
    };
    StepFootprint result;
    result.start = { ground(p_action.start.reads),
                     ground(p_action.start.writes) };
    result.end = { ground(p_action.end.reads), ground(p_action.end.writes) };
    result.durative = p_action.durative;
    result.start_coordinate = p_step.start;
    result.end_coordinate = p_step.start + p_step.duration;
    return result;
}

//! before[i][j]: event i must happen before event j (i < j in plan order).
using Before = std::vector<std::vector<bool>>;

// ----------------------------------------------------------------------------
//! Transitive closure, in plan order (i < k < j): what comes before the event
//! k comes before all that k comes before.
static void close(Before& p_before)
{
    std::size_t const count = p_before.size();
    for (std::size_t k = 0U; k < count; ++k)
    {
        for (std::size_t i = 0U; i < k; ++i)
        {
            if (!p_before[i][k])
            {
                continue;
            }
            for (std::size_t j = k + 1U; j < count; ++j)
            {
                p_before[i][j] = p_before[i][j] || p_before[k][j];
            }
        }
    }
}

// ----------------------------------------------------------------------------
//! True when i -> j follows from some i -> k -> j.
static bool isImplied(Before const& p_before, std::size_t p_i, std::size_t p_j)
{
    for (std::size_t k = p_i + 1U; k < p_j; ++k)
    {
        if (p_before[p_i][k] && p_before[k][p_j])
        {
            return true;
        }
    }
    return false;
}

// ----------------------------------------------------------------------------
std::vector<StepOrder> orderSteps(std::span<StepFootprint const> p_steps)
{
    // Events in plan order: by time, then step, then the start first.
    std::size_t const n = p_steps.size();
    std::vector<PlanEvent> events;
    for (std::size_t k = 0U; k < n; ++k)
    {
        events.push_back({ k, false });
        events.push_back({ k, true });
    }
    auto time = [&](PlanEvent const& p_event)
    {
        return p_event.end ? p_steps[p_event.step].end_coordinate
                           : p_steps[p_event.step].start_coordinate;
    };
    std::ranges::stable_sort(
        events,
        [&](PlanEvent const& p_a, PlanEvent const& p_b)
        {
            return std::make_tuple(time(p_a), p_a.step, p_a.end) <
                   std::make_tuple(time(p_b), p_b.step, p_b.end);
        });
    std::size_t const m = events.size();
    auto phase = [&](PlanEvent const& p_event) -> ActionSchema::Phase const&
    {
        return p_event.end ? p_steps[p_event.step].end
                           : p_steps[p_event.step].start;
    };

    Before before(m, std::vector<bool>(m, false));
    for (std::size_t j = 0U; j < m; ++j)
    {
        for (std::size_t i = 0U; i < j; ++i)
        {
            PlanEvent const& a = events[i];
            PlanEvent const& b = events[j];
            if (a.step == b.step)
            {
                before[i][j] = true; // A step starts before it ends.
                continue;
            }
            // A shared arm: the first step ends before the second one starts.
            // Steps that overlap in a temporal plan and share one are left
            // to the scheduler (the second waits for the resource).
            before[i][j] = interfere(phase(a), phase(b)) ||
                           (a.end && !b.end &&
                            (contend(p_steps[a.step].resources,
                                     p_steps[b.step].resources) ||
                             exclude(p_steps[a.step], p_steps[b.step])));
        }
    }
    close(before);
    // Reduction: keep i -> j unless some i -> k -> j; drop start -> own end.
    std::vector<StepOrder> result(n);
    for (std::size_t j = 0U; j < m; ++j)
    {
        for (std::size_t i = 0U; i < j; ++i)
        {
            PlanEvent const& a = events[i];
            PlanEvent const& b = events[j];
            if (!before[i][j] || a.step == b.step || isImplied(before, i, j))
            {
                continue;
            }
            StepOrder& order = result[b.step];
            (b.end ? order.end_after : order.start_after).push_back(a);
        }
    }
    return result;
}

// ----------------------------------------------------------------------------
bool sequential(std::span<StepOrder const> p_order)
{
    for (std::size_t k = 0U; k < p_order.size(); ++k)
    {
        std::vector<PlanEvent> const previous =
            k == 0U ? std::vector<PlanEvent>{}
                    : std::vector<PlanEvent>{ { k - 1U, true } };
        if (p_order[k].start_after != previous || !p_order[k].end_after.empty())
        {
            return false;
        }
    }
    return true;
}

} // namespace robotik
