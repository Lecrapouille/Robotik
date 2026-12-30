// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The PDDL planner at work. Three views:
// - plannerView: the goal, how far the plan went, what the robot believes,
//   every plan of the run, and an execution preview (Planner panel);
// - plannerTexts: the texts behind a plan: domain, generated problem,
//   planner output, generated behavior tree (Files > Planner);
// - beliefsView: the symbolic beliefs (also in the Autonomy workspace).

#include "UI/Ui.hpp"

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

// -----------------------------------------------------------------------------
//! Color of a plan state.
static ImVec4 colorOf(robotik::PlanState p_state)
{
    switch (p_state)
    {
        case robotik::PlanState::Succeeded:
            return GREEN;
        case robotik::PlanState::Failed:
            return RED;
        case robotik::PlanState::Waiting:
            return ORANGE;
        case robotik::PlanState::Idle:
        case robotik::PlanState::Planning:
        case robotik::PlanState::Executing:
            break;
    }
    return BLUE;
}

// -----------------------------------------------------------------------------
//! Color of a truth value.
static ImVec4 colorOf(robotik::Truth p_truth)
{
    switch (p_truth)
    {
        case robotik::Truth::True:
            return GREEN;
        case robotik::Truth::False:
            return RED;
        case robotik::Truth::Unknown:
            break;
    }
    return GREY;
}

// -----------------------------------------------------------------------------
//! Writes the texts of every plan of the run in @p_folder.
static std::string save(robotik::PlanExecutor const& p_executor,
                        std::filesystem::path const& p_folder)
{
    std::error_code error;
    std::filesystem::create_directories(p_folder, error);
    if (error)
    {
        return "Cannot create " + p_folder.string() + ": " + error.message();
    }
    robotik::Knowledge const& knowledge = p_executor.getKnowledge();
    std::ofstream(p_folder / knowledge.getFile().filename())
        << knowledge.getText();
    std::vector<robotik::PlanningRecord> const& history = p_executor.history();
    for (std::size_t i = 0U; i < history.size(); ++i)
    {
        std::string const n = std::to_string(i);
        std::ofstream(p_folder / ("problem_" + n + ".pddl"))
            << history[i].problem;
        std::ofstream(p_folder / ("plan_" + n + ".txt"))
            << "; " << history[i].cause << "\n"
            << history[i].result.report << history[i].result.diagnostics;
        if (!history[i].tree.empty())
        {
            std::ofstream(p_folder / ("plan_" + n + ".bt.yaml"))
                << history[i].tree;
        }
    }
    return "Saved " + std::to_string(history.size()) + " plan(s) in " +
           p_folder.string();
}

// -----------------------------------------------------------------------------
//! The planner of the loaded run, or null.
static robotik::PlanExecutor const* plannerOf(App const& p_app)
{
    return p_app.simulation
               ? p_app.simulation->mission().getDiagnostics().planner
               : nullptr;
}

// -----------------------------------------------------------------------------
//! Folder where Save PDDL writes the texts of the run.
static std::filesystem::path saveFolder(App const& p_app)
{
    return std::filesystem::current_path() / "planner" /
           p_app.simulation->scenario().mission.id;
}

// -----------------------------------------------------------------------------
//! Index of the plan whose texts are shown: the one picked in
//! History, else the last one. History must not be empty.
static std::size_t shownRecord(App& p_app,
                               robotik::PlanExecutor const& p_executor)
{
    std::size_t const count = p_executor.history().size();
    int& picked = p_app.ui.planner_record;
    if (picked >= static_cast<int>(count))
    {
        picked = -1;
    }
    return picked < 0 ? count - 1U : static_cast<std::size_t>(picked);
}

// -----------------------------------------------------------------------------
//! Placeholder when the scenario has no PDDL planner.
static void noPlanner()
{
    emptyState("This scenario has no planner.\nA scenario with a mission: "
               "and its PDDL domain finds the steps by itself.");
}

// -----------------------------------------------------------------------------
//! Goal and state. The goal stays on top: it is the order given to
//! the robot (one day written by a language model from a sentence).
static void goalHeader(App& p_app, robotik::PlanExecutor const& p_executor)
{
    std::string const goal = robotik::toString(p_executor.getGoal());
    ImGui::TextDisabled("GOAL");
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2F);
    ImGui::TextWrapped("%s", goal.c_str());
    ImGui::PopFont();

    badge(robotik::toString(p_executor.state()), colorOf(p_executor.state()));
    ImGui::SameLine();
    std::size_t const steps = p_executor.plan().size();
    float const progress =
        steps == 0U
            ? (p_executor.state() == robotik::PlanState::Succeeded ? 1.0F
                                                                   : 0.0F)
            : static_cast<float>(p_executor.done()) / static_cast<float>(steps);
    char overlay[48];
    std::snprintf(
        overlay, sizeof overlay, "step %zu / %zu", p_executor.done(), steps);
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, colorOf(p_executor.state()));
    ImGui::ProgressBar(
        progress,
        ImVec2(std::max(80.0F, ImGui::GetContentRegionAvail().x - 38.0F), 0.0F),
        overlay);
    ImGui::PopStyleColor();
    ImGui::TextDisabled(
        "Replans %u / %u", p_executor.replans(), p_executor.spec().max_replans);
    ImGui::SameLine();
    ImGui::BeginDisabled(p_app.simulation->finished());
    if (ImGui::SmallButton("Replan"))
    {
        p_app.simulation->mission().replan("asked by the user");
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip(
        "Drop the current plan and plan again from the beliefs");
    if (!p_executor.failure().empty())
    {
        bool const failed = p_executor.state() == robotik::PlanState::Failed;
        ImGui::PushStyleColor(ImGuiCol_Text, failed ? RED : ORANGE);
        ImGui::TextWrapped("%s%s",
                           failed ? "" : "Last replan: ",
                           p_executor.failure().c_str());
        ImGui::PopStyleColor();
    }
}

// -----------------------------------------------------------------------------
//! Every plan of the run. A click picks the plan whose texts
//! Files > Planner shows.
static void historyTable(App& p_app, robotik::PlanExecutor const& p_executor)
{
    std::vector<robotik::PlanningRecord> const& history = p_executor.history();
    if (history.empty())
    {
        ImGui::TextDisabled("No plan yet.");
        return;
    }
    std::size_t const shown = shownRecord(p_app, p_executor);
    if (!beginTable("history",
                    5,
                    ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
                        ImGuiTableFlags_Resizable))
    {
        return;
    }
    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn("Why", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("Result", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn("Search", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableHeadersRow();
    for (std::size_t i = 0U; i < history.size(); ++i)
    {
        robotik::PlanningRecord const& record = history[i];
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        char label[32];
        std::snprintf(label, sizeof label, "%zu", i);
        if (ImGui::Selectable(
                label, i == shown, ImGuiSelectableFlags_SpanAllColumns))
        {
            p_app.ui.planner_record =
                i + 1U == history.size() ? -1 : static_cast<int>(i);
        }
        ImGui::SetItemTooltip(
            "Pick this plan for Files > Planner (problem, output, tree)");
        ImGui::TableNextColumn();
        ImGui::Text("%.2f s", record.time.value());
        ImGui::TableNextColumn();
        ImGui::TextWrapped("%s", record.cause.c_str());
        ImGui::TableNextColumn();
        ImGui::TextColored(robotik::solved(record.result) ? GREEN : RED,
                           "%s %zu",
                           robotik::toString(record.result.status),
                           record.result.steps.size());
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%zu exp, %.1f ms",
                            record.result.expanded,
                            record.result.elapsed.value() * 1000.0);
    }
    endTable();
}

// -----------------------------------------------------------------------------
void beliefsView(App& p_app)
{
    robotik::PlanExecutor const* executor = plannerOf(p_app);
    if (executor == nullptr)
    {
        noPlanner();
        return;
    }
    bool& only_true = p_app.ui.beliefs_only_true;
    std::vector<robotik::ObservedAtom> const atoms =
        executor->getKnowledge().observe(
            p_app.simulation->mission().getCellContext());
    if (!beginTable("beliefs",
                    2,
                    ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV))
    {
        return;
    }
    ImGui::TableSetupColumn("Atom", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthFixed);
    // Headers drawn by hand: a click on Value is the filter, so it takes no
    // line of its own.
    ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
    ImGui::TableNextColumn();
    ImGui::TableHeader("Atom");
    ImGui::SetItemTooltip(
        "Atoms read now on the beliefs by the observers of the mission. True "
        "atoms go into the :init of the next problem. Unknown counts as false "
        "for the planner, but an effect read as unknown is not a failure: not "
        "seen does not mean false. Facts come from the scenario and never "
        "change.");
    ImGui::TableNextColumn();
    ImGui::TableHeader(only_true ? "True only" : "Value");
    if (ImGui::IsItemClicked())
    {
        only_true = !only_true;
    }
    ImGui::SetItemTooltip(only_true ? "Click to show every atom"
                                    : "Click to show the true atoms only");
    for (auto const& [atom, value] : atoms)
    {
        if (only_true && value != robotik::Truth::True)
        {
            continue;
        }
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(robotik::toString(atom).c_str());
        ImGui::TableNextColumn();
        ImGui::TextColored(colorOf(value), "%s", robotik::toString(value));
    }
    for (robotik::Literal const& fact :
         p_app.simulation->mission().getSpec().knowledge.facts)
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", robotik::toString(fact.atom).c_str());
        ImGui::TableNextColumn();
        ImGui::TextDisabled("fact");
    }
    endTable();
}

// -----------------------------------------------------------------------------
void plannerView(App& p_app)
{
    robotik::PlanExecutor const* executor = plannerOf(p_app);
    if (executor == nullptr)
    {
        noPlanner();
        return;
    }
    goalHeader(p_app, *executor);
    ImGui::Separator();
    float const room = ImGui::GetContentRegionAvail().y;
    // Keep the execution visible while reading beliefs or past searches.
    if (ImGui::BeginChild("planner details", ImVec2(0.0F, room * 0.48F)))
    {
        if (ImGui::BeginTabBar("planner details tabs"))
        {
            if (ImGui::BeginTabItem("Beliefs"))
            {
                beliefsView(p_app);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("History"))
            {
                if (ImGui::SmallButton("Open PDDL files"))
                {
                    selectWorkspace(p_app, Workspace::Plugin);
                    showPanel(p_app, PanelKind::Files);
                    p_app.ui.select_tab = FileTab::Planner;
                }
                historyTable(p_app, *executor);
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
    }
    ImGui::EndChild();
    ImGui::Separator();
    ImGui::TextDisabled("EXECUTION");
    ImGui::SameLine();
    if (ImGui::SmallButton("Open execution graph"))
        showPanel(p_app, PanelKind::Graph);
    if (ImGui::BeginChild("execution preview"))
        graphView(p_app, true);
    ImGui::EndChild();
}

// -----------------------------------------------------------------------------
void plannerTexts(App& p_app)
{
    robotik::PlanExecutor const* executor = plannerOf(p_app);
    if (executor == nullptr)
    {
        noPlanner();
        return;
    }
    robotik::Simulation& simulation = *p_app.simulation;
    std::vector<robotik::PlanningRecord> const& history = executor->history();
    std::filesystem::path const folder = saveFolder(p_app);

    // Which plan: the last one, or one picked in History.
    robotik::PlanningRecord const* record = nullptr;
    std::string n;
    if (!history.empty())
    {
        std::size_t const index = shownRecord(p_app, *executor);
        record = &history[index];
        n = std::to_string(index);
        char preview[160];
        std::snprintf(preview,
                      sizeof preview,
                      "plan %zu  (%.2f s, %s)%s",
                      index,
                      record->time.value(),
                      record->cause.c_str(),
                      p_app.ui.planner_record < 0 ? "  last" : "");
        ImGui::SetNextItemWidth(
            std::max(ImGui::GetContentRegionAvail().x - 110.0F, 120.0F));
        if (ImGui::BeginCombo("##record", preview))
        {
            for (std::size_t i = 0U; i < history.size(); ++i)
            {
                char item[160];
                std::snprintf(item,
                              sizeof item,
                              "plan %zu  (%.2f s, %s)",
                              i,
                              history[i].time.value(),
                              history[i].cause.c_str());
                if (ImGui::Selectable(item, i == index))
                {
                    p_app.ui.planner_record =
                        i + 1U == history.size() ? -1 : static_cast<int>(i);
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
    }
    else
    {
        ImGui::TextDisabled(
            "Not planned yet: the problem is what the planner would get now.");
        ImGui::SameLine();
    }
    if (ImGui::Button("Save PDDL"))
    {
        p_app.ui.planner_saved = save(*executor, folder);
    }
    ImGui::SetItemTooltip(
        "Write the domain, and each problem, plan and tree of the run, in %s",
        folder.string().c_str());
    if (!p_app.ui.planner_saved.empty())
    {
        ImGui::TextDisabled("%s", p_app.ui.planner_saved.c_str());
    }

    // The texts exchanged with the planner: what it got, what it answered,
    // and the tree made from its answer.
    if (!ImGui::BeginTabBar("planner texts"))
    {
        return;
    }
    if (ImGui::BeginTabItem("Domain"))
    {
        textView(executor->getKnowledge().getFile(),
                 executor->getKnowledge().getText());
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Problem"))
    {
        // Before the first plan: the problem as it would be asked now.
        if (record != nullptr)
        {
            textView(folder / ("problem_" + n + ".pddl"), record->problem);
        }
        else
        {
            textView(folder / "problem.pddl",
                     executor->problem(simulation.mission().getCellContext()));
        }
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Output"))
    {
        if (record != nullptr)
        {
            textView(folder / ("plan_" + n + ".txt"),
                     record->result.report + record->result.diagnostics);
        }
        else
        {
            emptyState("No plan yet.");
        }
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Generated tree"))
    {
        if (record != nullptr && !record->tree.empty())
        {
            textView(folder / ("plan_" + n + ".bt.yaml"), record->tree);
        }
        else
        {
            emptyState("No behavior tree for this plan.");
        }
        ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
}

// -----------------------------------------------------------------------------
void plannerPanel(App& p_app)
{
    if (beginPanel(p_app, PanelKind::Planner, "Planner"))
        plannerView(p_app);
    ImGui::End();
}
