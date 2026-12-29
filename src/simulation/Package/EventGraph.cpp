// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/EventGraph.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

// Only this file of Package includes TimedPetriNetEditor.
#include "Analysis/Analysis.hpp"
#include "IO/IO.hpp"
#include "MaxPlus/Algorithms.hpp"
#include "PetriNet/PetriNet.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace robotik
{

//! Below this, two durations are equal (s).
static constexpr double EPSILON_S = 1e-6;

// -----------------------------------------------------------------------------
EventGraph measureEventGraph(std::span<TimedRun const> p_runs,
                             Seconds p_snapshot)
{
    EventGraph graph;

    // Operations, sorted by name, with the mean and deviation of durations.
    std::map<std::string, std::vector<double>> durations;
    for (TimedRun const& run : p_runs)
    {
        durations[run.skill].push_back((run.end - run.start).value());
    }
    std::map<std::string, std::size_t> index;
    for (auto const& [name, values] : durations)
    {
        double mean = 0.0;
        for (double const v : values)
        {
            mean += v;
        }
        mean /= static_cast<double>(values.size());
        double variance = 0.0;
        for (double const v : values)
        {
            variance += (v - mean) * (v - mean);
        }
        variance /= static_cast<double>(values.size());
        index[name] = graph.operations.size();
        graph.operations.push_back({ name,
                                     Seconds(mean),
                                     Seconds(std::sqrt(variance)),
                                     values.size() });
    }

    // The runs of each resource, by start.
    std::map<std::string, std::vector<TimedRun const*>> by_resource;
    for (TimedRun const& run : p_runs)
    {
        for (std::string const& resource : run.resources)
        {
            by_resource[resource].push_back(&run);
        }
    }
    for (auto& [resource, runs] : by_resource)
    {
        std::ranges::stable_sort(runs,
                                 {},
                                 [](TimedRun const* r) noexcept
                                 { return r->start.value(); });

        // The circuit: the operations that follow each other. A pair seen
        // once only is the start or the end of the run, not the pattern.
        std::map<std::pair<std::size_t, std::size_t>, std::size_t> pairs;
        for (std::size_t i = 1U; i < runs.size(); ++i)
        {
            ++pairs[{ index.at(runs[i - 1U]->skill),
                      index.at(runs[i]->skill) }];
        }
        bool const few = runs.size() < 4U;
        // Last start of each operation before the snapshot: the arc from
        // the most recent one to the next holds the token.
        std::map<std::size_t, double> last;
        for (TimedRun const* run : runs)
        {
            if (run->start.value() <= p_snapshot.value())
            {
                last[index.at(run->skill)] = run->start.value();
            }
        }
        auto const lastStart = [&last](std::size_t p_op)
        {
            auto const found = last.find(p_op);
            return found == last.end()
                       ? -std::numeric_limits<double>::infinity()
                       : found->second;
        };
        for (auto const& [pair, count] : pairs)
        {
            if (!few && count < 2U)
            {
                continue;
            }
            auto const [from, to] = pair;
            std::size_t const tokens =
                (from == to || lastStart(from) > lastStart(to)) ? 1U : 0U;
            graph.places.push_back({ from, to, tokens, resource });
        }
        // A resource used by one run only: nothing repeats on it.
    }
    return graph;
}

// -----------------------------------------------------------------------------
//! Sum of the durations over the sum of the tokens of the places of one
//! resource (its own circuit); nothing without token.
static std::optional<double> circuitMean(EventGraph const& p_graph,
                                         std::string const& p_resource)
{
    double duration = 0.0;
    std::size_t tokens = 0U;
    for (EventGraph::Place const& place : p_graph.places)
    {
        if (place.resource == p_resource)
        {
            duration += p_graph.operations[place.from].duration.value();
            tokens += place.tokens;
        }
    }
    if (tokens == 0U)
    {
        return std::nullopt;
    }
    return duration / static_cast<double>(tokens);
}

// -----------------------------------------------------------------------------
// Howard reads the ids as indexes: transition i is operation i.
tpne::Net toPetriNet(EventGraph const& p_graph)
{
    tpne::Net net(tpne::TypeOfNet::TimedPetriNet);
    std::size_t const n = p_graph.operations.size();
    auto const at = [n](std::size_t p_i, float p_radius)
    {
        double const angle = 2.0 * 3.14159265358979 * static_cast<double>(p_i) /
                             static_cast<double>(std::max<std::size_t>(n, 1U));
        return std::pair<float, float>{
            400.0F + p_radius * static_cast<float>(std::cos(angle)),
            400.0F + p_radius * static_cast<float>(std::sin(angle))
        };
    };
    for (std::size_t i = 0U; i < n; ++i)
    {
        auto const [x, y] = at(i, 300.0F);
        net.position(net.addTransition(i, p_graph.operations[i].name)) = { x,
                                                                           y };
    }
    for (std::size_t j = 0U; j < p_graph.places.size(); ++j)
    {
        EventGraph::Place const& place = p_graph.places[j];
        auto const [x0, y0] = at(place.from, 300.0F);
        auto const [x1, y1] = at(place.to, 300.0F);
        net.position(net.addPlace(j, place.resource, place.tokens)) = {
            (x0 + x1) / 2.0F + 10.0F * static_cast<float>(j % 3U),
            (y0 + y1) / 2.0F + 10.0F * static_cast<float>(j % 3U)
        };
    }
    for (std::size_t j = 0U; j < p_graph.places.size(); ++j)
    {
        EventGraph::Place const& place = p_graph.places[j];
        (void)net.addArc(*net.findTransition(place.from),
                         *net.findPlace(j),
                         static_cast<float>(
                             p_graph.operations[place.from].duration.value()));
        (void)net.addArc(*net.findPlace(j), *net.findTransition(place.to));
    }
    return net;
}

// -----------------------------------------------------------------------------
CycleAnalysis analyseEventGraph(EventGraph const& p_graph)
{
    CycleAnalysis analysis;

    tpne::Net net = toPetriNet(p_graph);

    analysis.blocked = tpne::findTokenFreeCircuit(net);
    if (!analysis.blocked.empty() || p_graph.places.empty())
    {
        return analysis;
    }
    tpne::CriticalCycleResult const howard = tpne::findCriticalCycle(net);
    if (!howard.success || howard.durations.empty())
    {
        return analysis;
    }
    double const lambda = *std::ranges::max_element(howard.durations);
    analysis.cycle = Seconds(lambda);

    // The critical circuit: pairs of arcs transition -> place -> transition.
    // Several resources may join the same two operations: keep the place
    // that constrains most (duration - cycle * tokens).
    std::map<std::string, double> time_in;
    for (std::size_t k = 0U; k + 1U < howard.arcs.size(); k += 2U)
    {
        std::size_t const from = net.arcs()[howard.arcs[k]].from.id;
        std::size_t const to = net.arcs()[howard.arcs[k + 1U]].to.id;
        std::size_t best = p_graph.places.size();
        double best_slack = -std::numeric_limits<double>::infinity();
        for (std::size_t j = 0U; j < p_graph.places.size(); ++j)
        {
            EventGraph::Place const& place = p_graph.places[j];
            if (place.from != from || place.to != to)
            {
                continue;
            }
            double const slack = p_graph.operations[from].duration.value() -
                                 lambda * static_cast<double>(place.tokens);
            if (slack > best_slack)
            {
                best_slack = slack;
                best = j;
            }
        }
        if (best < p_graph.places.size())
        {
            analysis.critical.push_back(best);
            time_in[p_graph.places[best].resource] +=
                p_graph.operations[from].duration.value();
        }
    }
    // In the order of the circuit, from its first place.
    std::vector<std::size_t> ordered;
    for (std::size_t k = 0U;
         k < analysis.critical.size() && !analysis.critical.empty();
         ++k)
    {
        std::size_t const current =
            ordered.empty() ? analysis.critical.front() : ordered.back();
        if (!ordered.empty())
        {
            auto const next =
                std::ranges::find_if(analysis.critical,
                                     [&](std::size_t p_place) noexcept
                                     {
                                         return p_graph.places[p_place].from ==
                                                p_graph.places[current].to;
                                     });
            if (next == analysis.critical.end() || *next == ordered.front())
            {
                break;
            }
            ordered.push_back(*next);
        }
        else
        {
            ordered.push_back(current);
        }
    }
    if (ordered.size() == analysis.critical.size())
    {
        analysis.critical = std::move(ordered);
    }
    for (auto const& [resource, time] : time_in)
    {
        analysis.critical_resources.push_back(resource);
    }
    std::ranges::stable_sort(
        analysis.critical_resources,
        [&time_in](std::string const& a, std::string const& b)
        { return time_in.at(a) > time_in.at(b); });

    // A resource whose own circuit reaches the cycle time.
    std::set<std::string> resources;
    for (EventGraph::Place const& place : p_graph.places)
    {
        resources.insert(place.resource);
    }
    for (std::string const& resource : resources)
    {
        std::optional<double> const mean = circuitMean(p_graph, resource);
        if (mean && std::abs(*mean - lambda) < EPSILON_S)
        {
            analysis.bottleneck = resource;
            break;
        }
    }
    return analysis;
}

// -----------------------------------------------------------------------------
std::vector<TimedRun> timedRuns(SimulatedMission const& p_mission)
{
    SkillScheduler const& skills = p_mission.skills();
    ResourceManager const& resources = skills.getResources();
    // The trace dates a run by its first and last update: its resources
    // are free only at the update after the last one.
    Seconds const tick = p_mission.getCellContext().dt;
    std::vector<TimedRun> runs;
    for (SkillRun const& run : skills.trace())
    {
        if (run.state != SkillState::Succeeded)
        {
            continue;
        }
        TimedRun timed{ skills.name(run.skill), {}, run.start, run.end + tick };
        for (ResourceRequirement const& need :
             skills.description(run.skill).resources)
        {
            timed.resources.push_back(resources.getName(need.id));
        }
        runs.push_back(std::move(timed));
    }
    return runs;
}

// -----------------------------------------------------------------------------
CellTiming measureCell(SimulatedMission const& p_mission)
{
    CellTiming timing;
    timing.runs = timedRuns(p_mission);
    std::ranges::stable_sort(timing.runs,
                             {},
                             [](TimedRun const& r) noexcept
                             { return r.start.value(); });
    // The tokens are read in the middle of the run: the steady state.
    timing.graph = measureEventGraph(
        timing.runs, Seconds(p_mission.getCellContext().time.value() / 2.0));
    timing.analysis = analyseEventGraph(timing.graph);
    return timing;
}

// -----------------------------------------------------------------------------
Result<void> writeEventGraph(EventGraph const& p_graph,
                             std::filesystem::path const& p_file)
{
    std::string const error =
        tpne::saveToFile(toPetriNet(p_graph), p_file.string());
    if (!error.empty())
    {
        return failure(p_file.string() + ": " + error);
    }
    return success();
}

} // namespace robotik
