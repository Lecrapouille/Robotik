// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The Flowshop panel: how fast the cell repeats its work and what slows it
// down, measured by the chronometer of the core (robotik::measureCell, the
// same as robotik-run --flowshop). "Estimate the cycle" runs a fresh copy
// of the scenario as fast as possible, a slice of steps per frame (no
// thread: the web page has none), so the run shown is not touched.

#include "App.hpp"
#include "UI/Colors.hpp"
#include "UI/Ui.hpp"

#include "RobotIK/Simulation/Package/EventGraph.hpp"
#include "RobotIK/Simulation/Package/Liveness.hpp"
#include "RobotIK/Simulation/Scenario/FactoryFile.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include "Compages/Core/AABB.hpp"

#include "Editor/NetViewer.hpp"
#include "PetriNet/PetriNet.hpp"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

//! Step of the estimate: the one of robotik-run, so that both give the
//! same cycle time.
static constexpr double ESTIMATE_DT_S = 0.01;
//! Run of an estimate when the scenario has no timeout.
static constexpr double ESTIMATE_LIMIT_S = 600.0;
//! Wall time given to the estimate at each frame.
static constexpr double FRAME_BUDGET_S = 0.03;

//! What the panel keeps between frames, for one scenario.
struct FlowshopState
{
    //! The copy of the scenario that runs for an estimate, or nothing.
    std::optional<robotik::StandaloneSimulation> estimate;
    //! Simulated time the estimate runs.
    double limit = 0.0;
    //! The last measure, and where it comes from.
    std::optional<robotik::CellTiming> timing;
    std::string source;
    //! True when the measure is the one of an estimate: the run shown is
    //! no longer measured.
    bool estimated = false;
    //! Time of the run shown at its last measure.
    double measured_at = -1.0;
    //! The graph to draw and the arcs of its critical circuit.
    std::optional<tpne::Net> net;
    std::vector<std::size_t> critical_arcs;
    tpne::NetViewer viewer;
    //! The last check of the GRAFCET, or why it could not run; the tab to
    //! show once after a check.
    std::optional<robotik::LivenessReport> liveness;
    std::string liveness_error;
    bool show_liveness = false;
    //! An error or the file written by Export.
    std::string message;
    bool message_error = false;
    char file[256] = "flowshop.json";
    //! The factory file drawn by Display in Files, read again when it
    //! changes on the disk.
    std::filesystem::path factory_file;
    std::filesystem::file_time_type factory_time;
    std::optional<robotik::FactoryDesc> factory;
    std::string factory_error;
};

// -----------------------------------------------------------------------------
//! The state of the panel, made at the first use after a scenario load.
static FlowshopState& stateOf(App& p_app)
{
    if (p_app.ui.flowshop == nullptr)
    {
        p_app.ui.flowshop = std::make_shared<FlowshopState>();
    }
    return *p_app.ui.flowshop;
}

// -----------------------------------------------------------------------------
//! Keeps a new measure and builds the graph to draw.
static void keep(FlowshopState& p_state,
                 robotik::CellTiming p_timing,
                 std::string p_source)
{
    // The view keeps its pan and zoom while the graph keeps its shape.
    bool const refit = !p_state.net || p_state.net->transitions().size() !=
                                           p_timing.graph.operations.size();
    p_state.timing = std::move(p_timing);
    p_state.source = std::move(p_source);
    p_state.net = robotik::toPetriNet(p_state.timing->graph);
    p_state.critical_arcs.clear();
    std::set<std::size_t> const critical(p_state.timing->analysis.critical.begin(),
                                         p_state.timing->analysis.critical.end());
    tpne::Net::Arcs const& arcs = p_state.net->arcs();
    for (std::size_t a = 0U; a < arcs.size(); ++a)
    {
        // Place j of the net is place j of the graph.
        if (critical.contains(arcs[a].place().id))
        {
            p_state.critical_arcs.push_back(a);
        }
    }
    if (refit)
    {
        p_state.viewer.fit();
    }
}

// -----------------------------------------------------------------------------
//! The folder of the package of a scenario file: the folder of plugin.yaml.
static std::filesystem::path packageOf(std::filesystem::path const& p_file)
{
    for (std::filesystem::path dir = p_file.parent_path(); !dir.empty();
         dir = dir.parent_path())
    {
        if (std::filesystem::exists(dir / "plugin.yaml"))
        {
            return dir;
        }
        if (dir == dir.parent_path())
        {
            break;
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
//! Opens a copy of the scenario shown, with the same seed.
static void startEstimate(App& p_app, FlowshopState& p_state)
{
    robotik::StandaloneSimulation::PluginSetup setup;
    setup.plugins = packageOf(p_app.scenario_path);
    auto opened =
        robotik::StandaloneSimulation::openPlugin(p_app.scenario_path,
                                                  std::move(setup));
    if (!opened)
    {
        p_state.message = opened.error();
        p_state.message_error = true;
        return;
    }
    p_state.estimate.emplace(opened.take());
    p_state.estimate->simulation().reset(robotik::Seed{ p_app.seed });
    double const timeout =
        p_state.estimate->simulation().scenario().timeout.value();
    p_state.limit = timeout > 0.0 ? timeout : ESTIMATE_LIMIT_S;
    p_state.message.clear();
}

// -----------------------------------------------------------------------------
//! Runs the estimate for one frame; measures it when it ends.
static void advanceEstimate(FlowshopState& p_state)
{
    robotik::Simulation& simulation = p_state.estimate->simulation();
    auto const start = std::chrono::steady_clock::now();
    while (!simulation.finished() && simulation.time().value() < p_state.limit)
    {
        p_state.estimate->step(robotik::Seconds(ESTIMATE_DT_S));
        std::chrono::duration<double> const wall =
            std::chrono::steady_clock::now() - start;
        if (wall.count() > FRAME_BUDGET_S)
        {
            return;
        }
    }
    simulation.conclude();
    char text[96];
    std::snprintf(text, sizeof(text), "a fresh run of %.0f s (estimate)",
                  simulation.time().value());
    keep(p_state, robotik::measureCell(simulation.mission()), text);
    p_state.estimated = true;
    p_state.estimate.reset();
}

// -----------------------------------------------------------------------------
//! The buttons: estimate, measure the run shown, export.
static void toolbar(App& p_app, FlowshopState& p_state)
{
    // While the copy runs, only its progress and a way to stop it.
    if (p_state.estimate)
    {
        robotik::Simulation const& simulation = p_state.estimate->simulation();
        float const done = static_cast<float>(
            std::min(1.0, simulation.time().value() / p_state.limit));
        char overlay[64];
        std::snprintf(overlay, sizeof(overlay), "%.0f / %.0f s",
                      simulation.time().value(), p_state.limit);
        ImGui::ProgressBar(done, ImVec2(200.0F, 0.0F), overlay);
        ImGui::SameLine();
        if (ImGui::Button("Cancel"))
        {
            p_state.estimate.reset();
        }
        return;
    }

    // What can be measured: a whole run made on the side, or the rules alone.
    if (ImGui::Button("Estimate the cycle"))
    {
        startEstimate(p_app, p_state);
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip(
            "Runs a copy of this scenario as fast as possible, until its "
            "end or its timeout, then measures it (robotik-run --flowshop). "
            "The run shown does not change.");
    }
    ImGui::SameLine();
    if (ImGui::Button("Check liveness"))
    {
        robotik::Result<robotik::LivenessReport> checked =
            robotik::checkLiveness(p_app.simulation->mission());
        p_state.liveness_error = checked ? std::string() : checked.error();
        p_state.liveness.reset();
        if (checked)
        {
            p_state.liveness = checked.take();
        }
        p_state.show_liveness = true;
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip(
            "Looks, without a run, for a situation where the GRAFCET blocks: "
            "a robot that waits for a machine that waits for the robot "
            "(robotik-run --check).");
    }

    // Back to the run on the screen.
    if (p_state.estimated)
    {
        ImGui::SameLine();
        if (ImGui::Button("Measure the run shown"))
        {
            p_state.estimated = false;
            p_state.measured_at = -1.0;
        }
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("Forgets the estimate and measures the run "
                              "shown again, each second.");
        }
    }

    // The export needs a measure.
    if (!p_state.timing)
    {
        return;
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(180.0F);
    ImGui::InputText("##file", p_state.file, sizeof(p_state.file));
    ImGui::SameLine();
    if (ImGui::Button("Export"))
    {
        robotik::Result<void> const written =
            robotik::writeEventGraph(p_state.timing->graph, p_state.file);
        p_state.message_error = !written;
        p_state.message = written ? std::string("written: ") + p_state.file
                                  : written.error();
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("Writes the event graph for TimedPetriNetEditor.");
    }
}

// -----------------------------------------------------------------------------
//! Cycle time, parts per hour and what limits them.
static void summary(FlowshopState const& p_state)
{
    robotik::CellTiming const& timing = *p_state.timing;
    robotik::CycleAnalysis const& analysis = timing.analysis;
    ImGui::TextDisabled("From %s: %zu runs, %zu operations.",
                        p_state.source.c_str(),
                        timing.runs.size(),
                        timing.graph.operations.size());
    if (!analysis.blocked.empty())
    {
        std::string ops;
        for (std::size_t const op : analysis.blocked)
        {
            ops += ' ' + timing.graph.operations[op].name;
        }
        ImGui::TextColored(RED, "Blocked: a circuit without token:%s",
                           ops.c_str());
        return;
    }
    if (!analysis.cycle)
    {
        ImGui::TextUnformatted("No cycle: nothing repeats in this run.");
        return;
    }
    double const cycle = analysis.cycle->value();
    ImGui::Text("Cycle %.2f s   %.0f parts per hour", cycle, 3600.0 / cycle);
    ImGui::TextUnformatted("Limit:");
    ImGui::SameLine();
    if (analysis.bottleneck.empty())
    {
        ImGui::TextUnformatted("no resource alone, the order of the work, across");
    }
    else
    {
        ImGui::TextColored(RED, "%s", analysis.bottleneck.c_str());
        ImGui::SameLine();
        ImGui::TextUnformatted("on a critical circuit across");
    }
    for (std::string const& resource : analysis.critical_resources)
    {
        ImGui::SameLine();
        ImGui::TextColored(RED, "%s", resource.c_str());
    }
    ImGui::SameLine();
    helpMarker("The critical circuit is the loop of operations whose total "
               "time per part is the largest: it sets the cycle time. Only a "
               "faster operation on it shortens the cycle. A conveyor or a "
               "buffer costs less than a machine: give them room (tokens) so "
               "that the critical circuit stays on the expensive machine.");
}

// -----------------------------------------------------------------------------
//! The operations whose end starts a place of the critical circuit.
static std::set<std::size_t> criticalOperations(robotik::CellTiming const& p_timing)
{
    std::set<std::size_t> ops;
    for (std::size_t const place : p_timing.analysis.critical)
    {
        ops.insert(p_timing.graph.places[place].from);
    }
    return ops;
}

// -----------------------------------------------------------------------------
//! The runs of each resource on a time axis: three cycles from the middle
//! of the run, critical operations in red.
static void gantt(FlowshopState const& p_state)
{
    robotik::CellTiming const& timing = *p_state.timing;
    if (timing.runs.empty())
    {
        emptyState("No skill succeeded.");
        return;
    }

    // The rows are the resources; the critical operations are drawn in red.
    std::map<std::string, std::size_t> op_index;
    for (std::size_t i = 0U; i < timing.graph.operations.size(); ++i)
    {
        op_index[timing.graph.operations[i].name] = i;
    }
    std::set<std::size_t> const critical = criticalOperations(timing);
    std::set<std::string> rows;
    double first = timing.runs.front().start.value();
    double last = 0.0;
    for (robotik::TimedRun const& run : timing.runs)
    {
        rows.insert(run.resources.begin(), run.resources.end());
        last = std::max(last, run.end.value());
    }
    // Three cycles of the steady state, or the whole run.
    if (timing.analysis.cycle)
    {
        double const span = 3.0 * timing.analysis.cycle->value();
        double const middle = 0.5 * (first + last);
        if (last - first > span)
        {
            first = middle;
            last = middle + span;
        }
    }
    ImGui::TextDisabled("%.1f s to %.1f s. Red: an operation of the critical "
                        "circuit.", first, last);

    // The scale: the names on the left, the time on the rest of the width.
    float const label_w = 120.0F;
    float const row_h = ImGui::GetTextLineHeight() + 8.0F;
    ImVec2 const origin = ImGui::GetCursorScreenPos();
    float const width = std::max(100.0F, ImGui::GetContentRegionAvail().x - label_w);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    float const scale = width / static_cast<float>(std::max(last - first, 1e-6));
    std::size_t row = 0U;
    for (std::string const& resource : rows)
    {
        float const y = origin.y + static_cast<float>(row) * row_h;
        draw->AddText(ImVec2(origin.x, y + 3.0F),
                      ImGui::GetColorU32(ImGuiCol_Text),
                      resource.c_str());
        for (robotik::TimedRun const& run : timing.runs)
        {
            if (std::ranges::find(run.resources, resource) == run.resources.end() ||
                run.end.value() < first || run.start.value() > last)
            {
                continue;
            }

            // The part of the bar that is inside the window of time.
            float const x0 = origin.x + label_w +
                             static_cast<float>(std::max(run.start.value(), first) - first) * scale;
            float const x1 = origin.x + label_w +
                             static_cast<float>(std::min(run.end.value(), last) - first) * scale;
            auto const found = op_index.find(run.skill);
            bool const red = found != op_index.end() && critical.contains(found->second);
            ImVec4 const color = red ? RED : BLUE;
            ImVec2 const a(x0, y + 2.0F);
            ImVec2 const b(std::max(x1, x0 + 1.0F), y + row_h - 2.0F);
            draw->AddRectFilled(a, b, ImGui::GetColorU32(color), 2.0F);
            draw->AddRect(a, b, ImGui::GetColorU32(ImGuiCol_WindowBg), 2.0F);

            // The name when it fits; the tooltip has it always.
            if (b.x - a.x > ImGui::CalcTextSize(run.skill.c_str()).x + 4.0F)
            {
                draw->AddText(ImVec2(a.x + 2.0F, a.y + 1.0F),
                              IM_COL32(0, 0, 0, 255),
                              run.skill.c_str());
            }
            if (ImGui::IsMouseHoveringRect(a, b))
            {
                ImGui::SetTooltip("%s\n%.2f s to %.2f s (%.2f s)",
                                  run.skill.c_str(),
                                  run.start.value(),
                                  run.end.value(),
                                  (run.end - run.start).value());
            }
        }
        ++row;
    }
    ImGui::Dummy(ImVec2(label_w + width, static_cast<float>(rows.size()) * row_h));
}

// -----------------------------------------------------------------------------
//! One line per resource: its circuit, its time per part. The one that
//! reaches the cycle time is the bottleneck.
static void circuits(FlowshopState const& p_state)
{
    robotik::CellTiming const& timing = *p_state.timing;
    std::set<std::string> const on_critical(timing.analysis.critical_resources.begin(),
                                            timing.analysis.critical_resources.end());
    std::map<std::string, std::pair<double, std::size_t>> sums;
    std::map<std::string, std::vector<robotik::EventGraph::Place const*>> places;
    for (robotik::EventGraph::Place const& place : timing.graph.places)
    {
        auto& [duration, tokens] = sums[place.resource];
        duration += timing.graph.operations[place.from].duration.value();
        tokens += place.tokens;
        places[place.resource].push_back(&place);
    }
    // The operations of each circuit in their order, from the one after
    // the token (the next to start).
    std::map<std::string, std::string> names;
    for (auto const& [resource, list] : places)
    {
        auto const marked = std::ranges::find_if(
            list, [](robotik::EventGraph::Place const* p) noexcept { return p->tokens > 0U; });
        std::size_t op = (marked != list.end() ? *marked : list.front())->to;
        for (std::size_t k = 0U; k < list.size(); ++k)
        {
            names[resource] += (k == 0U ? "" : " > ") + timing.graph.operations[op].name;
            auto const next = std::ranges::find_if(
                list, [op](robotik::EventGraph::Place const* p) noexcept { return p->from == op; });
            if (next == list.end())
            {
                break;
            }
            op = (*next)->to;
        }
    }
    if (!beginTable("##circuits", 5))
    {
        return;
    }
    ImGui::TableSetupColumn("Resource");
    ImGui::TableSetupColumn("Operations");
    ImGui::TableSetupColumn("Time");
    ImGui::TableSetupColumn("Parts");
    ImGui::TableSetupColumn("Time per part");
    ImGui::TableHeadersRow();
    for (auto const& [resource, sum] : sums)
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (on_critical.contains(resource))
        {
            ImGui::TextColored(RED, "%s", resource.c_str());
        }
        else
        {
            ImGui::TextUnformatted(resource.c_str());
        }
        ImGui::TableNextColumn();
        ImGui::TextWrapped("%s", names[resource].c_str());
        ImGui::TableNextColumn();
        ImGui::Text("%.2f s", sum.first);
        ImGui::TableNextColumn();
        ImGui::Text("%zu", sum.second);
        ImGui::TableNextColumn();
        if (sum.second == 0U)
        {
            ImGui::TextColored(RED, "blocked");
        }
        else
        {
            ImGui::Text("%.2f s", sum.first / static_cast<double>(sum.second));
        }
    }
    endTable();
    ImGui::TextDisabled("Parts: the tokens of the circuit, how many parts the "
                        "resource works on at the same time.");
}

// -----------------------------------------------------------------------------
//! The processing times as a matrix: a row per resource (robot, machine,
//! conveyor), a column per operation in the order of the run, the mean
//! time of the operation where it holds the resource. The total of a row
//! is the work of the resource in one cycle: the largest one is a lower
//! bound of the cycle time.
static void matrix(FlowshopState const& p_state)
{
    robotik::CellTiming const& timing = *p_state.timing;
    std::size_t const count = timing.graph.operations.size();
    // Columns: the operations, by their first start in the run.
    std::vector<double> first(count, std::numeric_limits<double>::max());
    for (robotik::TimedRun const& run : timing.runs)
    {
        for (std::size_t i = 0U; i < count; ++i)
        {
            if (timing.graph.operations[i].name == run.skill)
            {
                first[i] = std::min(first[i], run.start.value());
            }
        }
    }
    std::vector<std::size_t> columns(count);
    for (std::size_t i = 0U; i < count; ++i)
    {
        columns[i] = i;
    }
    std::ranges::stable_sort(columns, {}, [&first](std::size_t i) noexcept { return first[i]; });
    // Rows: the resources; an operation holds the resources of the places
    // that leave it.
    std::map<std::string, std::set<std::size_t>> held;
    for (robotik::EventGraph::Place const& place : timing.graph.places)
    {
        held[place.resource].insert(place.from);
    }
    std::set<std::string> const on_critical(timing.analysis.critical_resources.begin(),
                                            timing.analysis.critical_resources.end());
    // A table has at most 64 columns in ImGui: the resource and the total
    // take two.
    std::size_t const shown = std::min<std::size_t>(count, 62U);
    if (!ImGui::BeginTable("##matrix",
                           static_cast<int>(shown + 2U),
                           ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                               ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY |
                               ImGuiTableFlags_SizingFixedFit,
                           // As high as its rows, so that the note shows below.
                           ImVec2(0.0F,
                                  static_cast<float>(held.size() + 2U) *
                                      ImGui::GetFrameHeightWithSpacing())))
    {
        return;
    }
    ImGui::TableSetupScrollFreeze(1, 1);
    ImGui::TableSetupColumn("Resource \\ operation");
    for (std::size_t k = 0U; k < shown; ++k)
    {
        ImGui::TableSetupColumn(timing.graph.operations[columns[k]].name.c_str());
    }
    ImGui::TableSetupColumn("Total");
    ImGui::TableHeadersRow();
    for (auto const& [resource, operations] : held)
    {
        bool const critical = on_critical.contains(resource);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (critical)
        {
            ImGui::TextColored(RED, "%s", resource.c_str());
        }
        else
        {
            ImGui::TextUnformatted(resource.c_str());
        }
        double total = 0.0;
        for (std::size_t k = 0U; k < count; ++k)
        {
            bool const holds = operations.contains(columns[k]);
            double const time =
                holds ? timing.graph.operations[columns[k]].duration.value() : 0.0;
            total += time;
            if (k >= shown)
            {
                continue;
            }
            ImGui::TableNextColumn();
            if (holds)
            {
                ImGui::Text("%.2f", time);
            }
            else
            {
                ImGui::TextDisabled(".");
            }
        }
        ImGui::TableNextColumn();
        if (critical)
        {
            ImGui::TextColored(RED, "%.2f s", total);
        }
        else
        {
            ImGui::Text("%.2f s", total);
        }
    }
    ImGui::EndTable();
    if (shown < count)
    {
        ImGui::TextDisabled("%zu operations not shown.", count - shown);
    }
    ImGui::PushStyleColor(ImGuiCol_Text,
                          ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("%s",
                       "A cell: the mean time (s) of the operation, which holds "
                       "the resource of the row. Total: the work of the "
                       "resource in one cycle; the cycle time cannot be "
                       "shorter. Red: on the critical circuit.");
    ImGui::PopStyleColor();
}

// -----------------------------------------------------------------------------
//! Mean, spread and number of the runs of each operation.
static void operations(FlowshopState const& p_state)
{
    robotik::CellTiming const& timing = *p_state.timing;
    std::set<std::size_t> const critical = criticalOperations(timing);
    if (!beginTable("##operations", 4))
    {
        return;
    }
    ImGui::TableSetupColumn("Operation");
    ImGui::TableSetupColumn("Duration");
    ImGui::TableSetupColumn("+/-");
    ImGui::TableSetupColumn("Runs");
    ImGui::TableHeadersRow();
    for (std::size_t i = 0U; i < timing.graph.operations.size(); ++i)
    {
        robotik::EventGraph::Operation const& op = timing.graph.operations[i];
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (critical.contains(i))
        {
            ImGui::TextColored(RED, "%s", op.name.c_str());
        }
        else
        {
            ImGui::TextUnformatted(op.name.c_str());
        }
        ImGui::TableNextColumn();
        ImGui::Text("%.2f s", op.duration.value());
        ImGui::TableNextColumn();
        ImGui::Text("%.3f s", op.deviation.value());
        ImGui::TableNextColumn();
        ImGui::Text("%zu", op.runs);
    }
    endTable();
}

// -----------------------------------------------------------------------------
//! The result of Check liveness: the blockings, how to reach them, the
//! transitions that never fire.
static void liveness(FlowshopState const& p_state)
{
    // The check failed, or was not asked yet.
    if (!p_state.liveness_error.empty())
    {
        ImGui::TextUnformatted(p_state.liveness_error.c_str());
        return;
    }
    if (!p_state.liveness)
    {
        emptyState("Check liveness: looks for a situation where the GRAFCET "
                   "blocks, without a run.");
        return;
    }

    // The answer, and how much was explored to give it.
    robotik::LivenessReport const& report = *p_state.liveness;
    if (report.blockings.empty())
    {
        ImGui::TextColored(GREEN, "No blocking%s.",
                           report.complete ? "" : " among the situations explored");
    }
    else
    {
        ImGui::TextColored(RED, "The GRAFCET can block.");
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%zu situations%s", report.situations,
                        report.complete ? "" : ", stopped at the limit");
    ImGui::SameLine();
    helpMarker("Every situation the GRAFCET can reach, with its rules (the "
               "transitions that can fire fire together). Between two, one "
               "skill gets its resources and starts, or succeeds, or an input "
               "changes. A blocking: no skill runs, a step waits, and no value "
               "of the inputs lets it go. The check assumes that every skill "
               "succeeds.");

    // The inputs that the check did not compute: it tried both values.
    if (!report.free_inputs.empty())
    {
        std::string inputs;
        for (std::string const& input : report.free_inputs)
        {
            inputs += ' ' + input;
        }
        ImGui::TextDisabled("Taken as free (any value):%s", inputs.c_str());
    }

    // Each blocking: what waits, then the story that leads to it.
    for (std::size_t i = 0U; i < report.blockings.size(); ++i)
    {
        robotik::LivenessReport::Blocking const& blocking = report.blockings[i];
        ImGui::PushID(static_cast<int>(i));
        ImGui::SeparatorText(i == 0U ? "Shortest blocking" : "Another blocking");
        for (std::string const& wait : blocking.waits)
        {
            ImGui::TextColored(RED, "%s", wait.c_str());
        }
        if (ImGui::TreeNode("How", "How it gets there (%zu events)",
                            blocking.trace.size()))
        {
            for (std::size_t k = 0U; k < blocking.trace.size(); ++k)
            {
                ImGui::Text("%zu. %s", k + 1U, blocking.trace[k].c_str());
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (!report.never_fired.empty())
    {
        ImGui::SeparatorText("Transitions that never fire");
        for (std::string const& name : report.never_fired)
        {
            ImGui::TextDisabled("%s", name.c_str());
        }
    }
}

// -----------------------------------------------------------------------------
void flowshopPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Flowshop, "Flowshop"))
    {
        ImGui::End();
        return;
    }
    flowshopView(p_app);
    ImGui::End();
}

// -----------------------------------------------------------------------------
void flowshopView(App& p_app)
{
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        return;
    }

    // A step of the estimate, when one runs.
    FlowshopState& state = stateOf(p_app);
    if (state.estimate)
    {
        advanceEstimate(state);
    }
    // The run shown, measured again each simulated second (and after a
    // reset, when its time goes back).
    double const now = p_app.simulation->time().value();
    if (!state.estimated && (now < state.measured_at || now >= state.measured_at + 1.0))
    {
        state.measured_at = now;
        char text[96];
        std::snprintf(text, sizeof(text), "the run shown, at %.0f s", now);
        keep(state, robotik::measureCell(p_app.simulation->mission()), text);
    }

    // The commands, and what the last one said.
    toolbar(p_app, state);
    if (!state.message.empty())
    {
        if (state.message_error)
        {
            ImGui::TextColored(RED, "%s", state.message.c_str());
        }
        else
        {
            ImGui::TextDisabled("%s", state.message.c_str());
        }
    }
    if (!state.timing)
    {
        emptyState("No measure yet.");
        return;
    }

    // The same measure, seen in several ways.
    summary(state);
    if (!ImGui::BeginTabBar("##flowshop"))
    {
        return;
    }
    if (ImGui::BeginTabItem("Event graph"))
    {
        ImGui::TextDisabled("An operation per skill; a place per resource "
                            "between two operations. Red: the critical "
                            "circuit. Drag to pan, wheel to zoom.");
        tpne::NetViewer::Options options;
        options.highlighted_arcs = &state.critical_arcs;
        state.viewer.draw("##eventgraph", *state.net, options);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Gantt"))
    {
        gantt(state);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Matrix"))
    {
        matrix(state);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Circuits"))
    {
        circuits(state);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Operations"))
    {
        operations(state);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Liveness",
                            nullptr,
                            state.show_liveness ? ImGuiTabItemFlags_SetSelected : 0))
    {
        liveness(state);
        ImGui::EndTabItem();
    }
    state.show_liveness = false;
    ImGui::EndTabBar();
}

// -----------------------------------------------------------------------------
void markCritical(App& p_app)
{
    if (p_app.ui.flowshop == nullptr || !p_app.ui.flowshop->timing ||
        !p_app.scene || !p_app.simulation)
    {
        return;
    }
    robotik::CycleAnalysis const& analysis = p_app.ui.flowshop->timing->analysis;
    if (analysis.critical_resources.empty())
    {
        return;
    }
    compages::renderer::DebugDraw& debug = p_app.scene->debug();
    compages::Vector3f const red(0.90F, 0.25F, 0.25F);
    for (std::string const& resource : analysis.critical_resources)
    {
        // A device of a robot (robot.device): a box around the robot.
        std::string const owner = resource.substr(0U, resource.find('.'));
        if (resource.find('.') != std::string::npos)
        {
            if (robotik::RobotRuntime const* runtime =
                    p_app.simulation->cell().findRuntime(owner))
            {
                // In the world frame of the cell (z up), drawn through its
                // entity (the renderer has y up).
                robotik::Vector3 const at = runtime->getTrueBase().pose.position;
                compages::Vector3f const foot(static_cast<float>(at.x),
                                              static_cast<float>(at.y),
                                              static_cast<float>(at.z));
                compages::Vector3f const half(0.35F, 0.35F, 0.0F);
                compages::Vector3f const height(0.0F, 0.0F, 1.1F);
                debug.box(compages::AABB::fromCorners(foot - half, foot + half + height),
                          p_app.simulation->cell().worldFrame().worldMatrix(),
                          red);
            }
            continue;
        }
        // A resource named as an object of the world (a machine).
        p_app.world->each<robotik::ecs::Shape>(
            [&](compages::world::Entity p_entity, robotik::ecs::Shape const& p_shape)
            {
                if (p_shape.name != resource)
                {
                    return;
                }
                compages::Vector3f const pad(
                    0.55F * static_cast<float>(p_shape.size[0].value()),
                    0.55F * static_cast<float>(p_shape.size[1].value()),
                    0.55F * static_cast<float>(p_shape.size[2].value()));
                debug.box(compages::AABB::fromCorners(-pad, pad),
                          p_entity.worldMatrix(),
                          red);
            });
    }
}

// -----------------------------------------------------------------------------
void factoryView(App& p_app, std::filesystem::path const& p_file)
{
    FlowshopState& state = stateOf(p_app);

    // Read the file again only when it changed.
    std::error_code error;
    std::filesystem::file_time_type const time =
        std::filesystem::last_write_time(p_file, error);
    if (p_file != state.factory_file || time != state.factory_time)
    {
        state.factory_file = p_file;
        state.factory_time = time;
        state.factory.reset();
        state.factory_error.clear();
        robotik::Result<robotik::FactoryDesc> loaded = robotik::loadFactory(p_file);
        if (loaded)
        {
            state.factory = loaded.take();
        }
        else
        {
            state.factory_error = loaded.error();
        }
    }
    if (!state.factory)
    {
        ImGui::TextColored(RED, "%s", state.factory_error.c_str());
        return;
    }

    // What it is, and its table of times (a factory may have none).
    robotik::FactoryDesc const& factory = *state.factory;
    ImGui::Text("Factory %s", factory.id.c_str());
    if (!factory.description.empty())
    {
        ImGui::TextWrapped("%s", factory.description.c_str());
    }
    robotik::Result<robotik::FlowshopTable> loaded = robotik::flowshopOf(factory);
    if (!loaded)
    {
        ImGui::TextColored(ORANGE, "%s", loaded.error().c_str());
        return;
    }
    robotik::FlowshopTable const table = loaded.take();
    // The slowest machine, and the tour of a pallet shared by the pallets:
    // the largest of them is the cycle time (robotik::cycleTime).
    double slowest = 0.0;
    double tour = 0.0;
    for (robotik::FlowshopTable::Row const& row : table.rows)
    {
        slowest = std::max(slowest, row.time.value() / static_cast<double>(row.units));
        tour += row.time.value();
    }
    double const per_pallet = tour / static_cast<double>(table.pallets);

    // One row per machine; the one that sets the pace is red.
    ImGui::SeparatorText("Flowshop");
    if (!beginTable("##factory", 5))
    {
        return;
    }
    char pallets[64];
    std::snprintf(pallets, sizeof(pallets), "parts x %zu", table.pallets);
    ImGui::TableSetupColumn("Machine \\ pallet");
    ImGui::TableSetupColumn("Kind");
    ImGui::TableSetupColumn("Units");
    ImGui::TableSetupColumn(pallets);
    ImGui::TableSetupColumn("Time per part");
    ImGui::TableHeadersRow();
    for (robotik::FlowshopTable::Row const& row : table.rows)
    {
        double const rate = row.time.value() / static_cast<double>(row.units);
        bool const bottleneck = rate >= slowest && slowest >= per_pallet;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (bottleneck)
        {
            ImGui::TextColored(RED, "%s", row.machine.c_str());
        }
        else
        {
            ImGui::TextUnformatted(row.machine.c_str());
        }
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(row.buffer ? "conveyor" : "cell");
        ImGui::TableNextColumn();
        ImGui::Text("%zu", row.units);
        ImGui::TableNextColumn();
        ImGui::Text("%.2f s", row.time.value());
        ImGui::TableNextColumn();
        ImGui::Text("%.2f s", rate);
    }
    endTable();

    // Too few pallets: they set the pace, not a machine.
    if (per_pallet > slowest)
    {
        ImGui::TextColored(RED,
                           "Tour of a pallet: %.2f s / %zu pallets = %.2f s",
                           tour,
                           table.pallets,
                           per_pallet);
    }
    else
    {
        ImGui::Text("Tour of a pallet: %.2f s / %zu pallets = %.2f s",
                    tour,
                    table.pallets,
                    per_pallet);
    }
    if (std::optional<robotik::Seconds> const cycle = robotik::cycleTime(factory))
    {
        ImGui::Text("Cycle time: %.2f s (%ld parts per hour)",
                    cycle->value(),
                    std::lround(3600.0 / cycle->value()));
    }
    ImGui::PushStyleColor(ImGuiCol_Text,
                          ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("%s",
                       "A row is a machine: a cell, or a conveyor whose units "
                       "are the parts it carries at once. Every part takes the "
                       "rows from the top. The cycle time is the largest of the "
                       "time per part of a machine and the tour of a pallet "
                       "shared by the pallets. Red: what gives it. The factory "
                       "runs in robotik-run only.");
    ImGui::PopStyleColor();
}
