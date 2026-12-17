// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The robot cell of the course "Graphes d'événements et algèbre (max,+)":
// one arm serves M1 (machining 10 s) then M2 (control 6 s).
//   a: take a part from the stock, load M1   (arm, m1)  3 s
//   b: move the part from M1 to M2           (arm, m1, m2)  2 s
//   c: take the part out of M2               (arm, m2)  2 s
// S1 does one part from start to end (a b c); S2 reloads M1 as soon as it
// is empty (b a c): two parts in the cell.

#include "main.hpp"

#include "RobotIK/Simulation/Package/EventGraph.hpp"

#include <deque>
#include <map>

namespace
{

//! One operation of the cell.
struct Op
{
    std::string name;
    double duration;
    std::vector<std::string> resources;
};

// -----------------------------------------------------------------------------
//! Plays the cell at the earliest: an operation starts when it is the next
//! one of each of its resources and they are all free. @p p_orders gives the
//! operations of each resource, in order.
std::vector<robotik::TimedRun>
play(std::vector<Op> const& p_ops,
     std::map<std::string, std::deque<std::string>> p_orders)
{
    std::map<std::string, double> free;
    std::vector<robotik::TimedRun> runs;
    for (bool progress = true; progress;)
    {
        progress = false;
        Op const* next = nullptr;
        double start = 0.0;
        for (Op const& op : p_ops)
        {
            bool ready = true;
            double at = 0.0;
            for (std::string const& r : op.resources)
            {
                ready = ready && !p_orders[r].empty() && p_orders[r].front() == op.name;
                at = std::max(at, free[r]);
            }
            if (ready && (next == nullptr || at < start))
            {
                next = &op;
                start = at;
            }
        }
        if (next != nullptr)
        {
            progress = true;
            for (std::string const& r : next->resources)
            {
                p_orders[r].pop_front();
                free[r] = start + next->duration;
            }
            runs.push_back({ next->name,
                             next->resources,
                             robotik::Seconds(start),
                             robotik::Seconds(start + next->duration) });
        }
    }
    return runs;
}

// -----------------------------------------------------------------------------
//! Repeats @p p_cycle @p p_times after @p p_first.
std::deque<std::string> repeat(std::vector<std::string> const& p_first,
                               std::vector<std::string> const& p_cycle,
                               int p_times)
{
    std::deque<std::string> out(p_first.begin(), p_first.end());
    for (int i = 0; i < p_times; ++i)
    {
        out.insert(out.end(), p_cycle.begin(), p_cycle.end());
    }
    return out;
}

// -----------------------------------------------------------------------------
//! Time between the two last starts of @p p_name.
double lastPeriod(std::vector<robotik::TimedRun> const& p_runs,
                  std::string const& p_name)
{
    std::vector<double> starts;
    for (robotik::TimedRun const& run : p_runs)
    {
        if (run.skill == p_name)
        {
            starts.push_back(run.start.value());
        }
    }
    return starts[starts.size() - 1U] - starts[starts.size() - 2U];
}

std::vector<Op> const CELL = { { "a", 3.0, { "arm", "m1" } },
                               { "M1", 10.0, { "m1" } },
                               { "b", 2.0, { "arm", "m1", "m2" } },
                               { "M2", 6.0, { "m2" } },
                               { "c", 2.0, { "arm", "m2" } } };

} // namespace

// -----------------------------------------------------------------------------
TEST(EventGraph, OnePartAtATimeIsLimitedByTheRobotTour)
{
    int const n = 20;
    std::vector<robotik::TimedRun> const runs =
        play(CELL,
             { { "arm", repeat({}, { "a", "b", "c" }, n) },
               { "m1", repeat({}, { "a", "M1", "b" }, n) },
               { "m2", repeat({}, { "b", "M2", "c" }, n) } });
    ASSERT_EQ(runs.size(), 5U * n);

    robotik::EventGraph const graph =
        robotik::measureEventGraph(runs, runs[runs.size() / 2U].start);
    ASSERT_EQ(graph.operations.size(), 5U);
    EXPECT_EQ(graph.places.size(), 9U); // three circuits of three places

    robotik::CycleAnalysis const a = robotik::analyseEventGraph(graph);
    ASSERT_TRUE(a.cycle);
    EXPECT_NEAR(a.cycle->value(), 23.0, 1e-6); // 157 parts per hour
    EXPECT_NEAR(lastPeriod(runs, "a"), 23.0, 1e-6);
    // The circuit a M1 b M2 c crosses the three resources: no machine alone
    // is the limit, the order of the robot is.
    EXPECT_EQ(a.bottleneck, "");
    EXPECT_EQ(a.critical_resources.front(), "m1");
    EXPECT_EQ(a.critical_resources.size(), 3U);
    EXPECT_TRUE(a.blocked.empty());
}

// -----------------------------------------------------------------------------
TEST(EventGraph, ReloadingM1FirstMakesM1TheBottleneck)
{
    int const n = 20;
    std::vector<robotik::TimedRun> const runs =
        play(CELL,
             { { "arm", repeat({ "a" }, { "b", "a", "c" }, n) },
               { "m1", repeat({}, { "a", "M1", "b" }, n) },
               { "m2", repeat({}, { "b", "M2", "c" }, n) } });

    robotik::CycleAnalysis const a = robotik::analyseEventGraph(
        robotik::measureEventGraph(runs, runs[runs.size() / 2U].start));
    ASSERT_TRUE(a.cycle);
    EXPECT_NEAR(a.cycle->value(), 15.0, 1e-6); // 240 parts per hour, +53 %
    EXPECT_NEAR(lastPeriod(runs, "a"), 15.0, 1e-6);
    // M1 alone: load 3 + machine 10 + unload 2.
    EXPECT_EQ(a.bottleneck, "m1");
}

// -----------------------------------------------------------------------------
TEST(EventGraph, ACircuitWithoutTokenBlocks)
{
    using namespace robotik::literals;
    // M1 waits for the unload, the unload waits for M1: no part to start.
    robotik::EventGraph graph;
    graph.operations = { { "Machine", 10.0_s }, { "Unload", 3.0_s } };
    graph.places = { { 0U, 1U, 0U, "m1" }, { 1U, 0U, 0U, "m1" } };
    robotik::CycleAnalysis const a = robotik::analyseEventGraph(graph);
    EXPECT_FALSE(a.cycle);
    EXPECT_EQ(a.blocked.size(), 2U);

    // One part at a time.
    graph.places[1].tokens = 1U;
    robotik::CycleAnalysis const b = robotik::analyseEventGraph(graph);
    ASSERT_TRUE(b.cycle);
    EXPECT_NEAR(b.cycle->value(), 13.0, 1e-6);
    EXPECT_EQ(b.bottleneck, "m1");
}
