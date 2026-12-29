// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TimelinePanel.cpp
//! The Timeline panel: what the skills did, on one time axis.
//!
//! One row per skill, grouped by robot when there are several, then one row
//! per resource (who held it, when it was in fault). By default the window
//! of time follows the present and keeps its width, so a phase keeps its
//! size while the run goes on. The wheel zooms, a drag or Shift+wheel moves
//! in time, a double-click follows the present again. Hovering a phase shows
//! its details; the line under the rows reads the phase hovered or clicked,
//! or what ran at the time under the mouse.
//!
//! @par Contract
//! Reads the scheduler trace (SkillScheduler::trace) and the resource
//! manager; never commands them. The simulation cannot go back in time: the
//! cursor inspects the past, it does not replay it.
// ****************************************************************************

#include "Views/SkillView.hpp"
#include "UI/Ui.hpp"

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

//! Narrowest and widest windows of time, in seconds.
static constexpr double MIN_WINDOW_S = 0.2;
static constexpr double MAX_WINDOW_S = 7200.0;
//! Share of the window kept after the present when following it.
static constexpr double LEAD = 0.04;
//! Fewest pixels between two ticks of the ruler.
static constexpr float TICK_PX = 70.0F;

// ****************************************************************************
//! What one row of the Timeline shows.
// ****************************************************************************
enum class RowKind : std::uint8_t
{
    TreeFailure, //!< A composite or decorator of the tree that failed.
    Robot,       //!< Header of the skills of one robot (several robots).
    Skill,       //!< The phases of one skill.
    Resources,   //!< Header of the resource rows.
    Resource,    //!< Who held one resource, and its faults.
};

// ****************************************************************************
//! One row: its kind, the index of what it shows, the robot it belongs to.
// ****************************************************************************
struct Row
{
    RowKind kind = RowKind::Skill;
    //! Tree failure, skill or resource index.
    std::size_t index = 0;
    std::string label;
    std::string robot;
};

// ****************************************************************************
//! The window of time drawn and its pixel scale.
// ****************************************************************************
struct TimeAxis
{
    double t0 = 0.0;
    double t1 = 1.0;
    //! Left edge and width of the lanes, in screen pixels.
    float x = 0.0F;
    float width = 1.0F;
};

// -----------------------------------------------------------------------------
//! Screen x of time @p_t.
static float xOf(TimeAxis const& p_axis, double p_t)
{
    return p_axis.x + static_cast<float>((p_t - p_axis.t0) /
                                         (p_axis.t1 - p_axis.t0)) *
                          p_axis.width;
}

// -----------------------------------------------------------------------------
//! Time at screen x @p_x.
static double timeAt(TimeAxis const& p_axis, float p_x)
{
    return p_axis.t0 + static_cast<double>((p_x - p_axis.x) / p_axis.width) *
                           (p_axis.t1 - p_axis.t0);
}

// -----------------------------------------------------------------------------
//! "12.4 s", with more digits when the window is narrow.
static std::string formatTime(double p_t, double p_step)
{
    char text[32];
    if (p_step < 1.0)
    {
        std::snprintf(text, sizeof text, "%.1f s", p_t);
    }
    else
    {
        std::snprintf(text, sizeof text, "%g s", std::round(p_t));
    }
    return text;
}

// -----------------------------------------------------------------------------
//! Robot a skill drives: its description, else the first robot.
static std::string const& robotOf(robotik::SimulatedMission const& p_mission,
                                  robotik::SkillId p_id)
{
    static std::string const none;
    std::string const& robot = p_mission.skills().description(p_id).robot;
    if (!robot.empty() || p_mission.cell().robots().empty())
    {
        return robot.empty() ? none : robot;
    }
    return p_mission.cell().robots().front()->getId();
}

// -----------------------------------------------------------------------------
//! True when @p_folded lists @p_robot.
static bool isFolded(TimelineView const& p_view, std::string const& p_robot)
{
    return std::ranges::find(p_view.folded, p_robot) != p_view.folded.end();
}

// -----------------------------------------------------------------------------
//! Folds or unfolds the rows of @p_robot.
static void toggleFolded(TimelineView& p_view, std::string const& p_robot)
{
    auto const at = std::ranges::find(p_view.folded, p_robot);
    if (at == p_view.folded.end())
    {
        p_view.folded.push_back(p_robot);
    }
    else
    {
        p_view.folded.erase(at);
    }
}

// -----------------------------------------------------------------------------
//! Short text written inside a phase.
static std::string phaseText(robotik::SkillScheduler const& p_skills,
                             robotik::ResourceManager const& p_resources,
                             robotik::SkillRun const& p_run)
{
    switch (p_run.state)
    {
        case robotik::SkillState::Waiting:
            if (p_run.reason == robotik::SkillReason::Precondition)
            {
                return "waits: precondition";
            }
            if (p_run.blocker != robotik::NO_RESOURCE)
            {
                return "waits: " + p_resources.getName(p_run.blocker);
            }
            return "waits";
        case robotik::SkillState::Failed:
            return "failed";
        case robotik::SkillState::Cancelled:
            return robotik::toString(p_run.reason);
        case robotik::SkillState::Stopping:
            return "stopping";
        case robotik::SkillState::Idle:
        case robotik::SkillState::Running:
        case robotik::SkillState::Succeeded:
            break;
    }
    return p_skills.name(p_run.skill);
}

// -----------------------------------------------------------------------------
//! Last phase of skill @p_id in @p_trace, or NO_PHASE.
static std::size_t lastPhase(std::span<robotik::SkillRun const> p_trace,
                             robotik::SkillId p_id)
{
    for (std::size_t i = p_trace.size(); i > 0U; --i)
    {
        if (p_trace[i - 1U].skill == p_id)
        {
            return i - 1U;
        }
    }
    return NO_PHASE;
}

// -----------------------------------------------------------------------------
//! End of phase @p_index: the present while it goes on (its last update
//! may be one step older than the clock).
static double phaseEnd(robotik::SkillScheduler const& p_skills,
                       robotik::SkillRun const& p_run,
                       bool p_last,
                       double p_now)
{
    bool const ongoing = p_last && p_skills.state(p_run.skill) == p_run.state &&
                         (p_run.state == robotik::SkillState::Running ||
                          p_run.state == robotik::SkillState::Waiting);
    return ongoing ? std::max(p_now, p_run.end.value()) : p_run.end.value();
}

// -----------------------------------------------------------------------------
//! Index of the last phase of each skill in @p_trace (NO_PHASE: none).
static std::vector<std::size_t>
lastPhases(std::span<robotik::SkillRun const> p_trace, std::size_t p_skills)
{
    std::vector<std::size_t> last(p_skills, NO_PHASE);
    for (std::size_t i = 0; i < p_trace.size(); ++i)
    {
        last[p_trace[i].skill] = i;
    }
    return last;
}

// -----------------------------------------------------------------------------
//! One sentence on phase @p_index: skill, state, reason, times.
static std::string phaseSentence(robotik::Simulation const& p_simulation,
                                 std::size_t p_index)
{
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    robotik::ResourceManager const& resources =
        p_simulation.cell().getResources();
    robotik::SkillRun const& run = skills.trace()[p_index];
    std::string text = skills.name(run.skill);
    text += " · ";
    text += robotik::toString(run.state);
    bool const current = lastPhase(skills.trace(), run.skill) == p_index &&
                         skills.state(run.skill) == run.state;
    std::string const why = current ? skillWhy(skills, resources, run.skill)
                                    : std::string();
    if (!why.empty())
    {
        text += " · " + why;
    }
    else if (run.reason != robotik::SkillReason::None)
    {
        text += " · " + describeReason(run, skills);
    }
    double const end =
        phaseEnd(skills, run, lastPhase(skills.trace(), run.skill) == p_index,
                 p_simulation.time().value());
    char times[96];
    std::snprintf(times,
                  sizeof times,
                  " · %.2f s to %.2f s (%.2f s)",
                  run.start.value(),
                  end,
                  end - run.start.value());
    text += times;
    return text;
}

// -----------------------------------------------------------------------------
//! What ran and what waited at time @p_t.
static std::string momentSentence(robotik::Simulation const& p_simulation,
                                  double p_t)
{
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    robotik::ResourceManager const& resources =
        p_simulation.cell().getResources();
    std::string running;
    std::string waiting;
    double const eps = 1e-6;
    std::span<robotik::SkillRun const> const trace = skills.trace();
    std::vector<std::size_t> const last = lastPhases(trace, skills.size());
    double const now = p_simulation.time().value();
    for (std::size_t i = 0; i < trace.size(); ++i)
    {
        robotik::SkillRun const& run = trace[i];
        double const end = phaseEnd(skills, run, last[run.skill] == i, now);
        if (run.start.value() > p_t + eps || end < p_t - eps)
        {
            continue;
        }
        if (run.state == robotik::SkillState::Waiting)
        {
            waiting += waiting.empty() ? "" : ", ";
            waiting += skills.name(run.skill);
            if (run.blocker != robotik::NO_RESOURCE)
            {
                waiting += " (" + resources.getName(run.blocker) + ")";
            }
        }
        else
        {
            running += running.empty() ? "" : ", ";
            running += skills.name(run.skill);
        }
    }
    char head[32];
    std::snprintf(head, sizeof head, "%.2f s", p_t);
    std::string text = head;
    text += " · running: " + (running.empty() ? std::string("-") : running);
    if (!waiting.empty())
    {
        text += " · waiting: " + waiting;
    }
    return text;
}

// -----------------------------------------------------------------------------
//! Window of time shown, from the view and the present.
static void timeWindow(TimelineView const& p_view,
                       double p_now,
                       double& p_t0,
                       double& p_t1)
{
    if (p_view.whole_run)
    {
        p_t0 = 0.0;
        p_t1 = std::max(p_now, 1.0) * (1.0 + LEAD);
    }
    else if (p_view.follow)
    {
        // Keep early actions readable instead of reserving empty future time.
        double const width =
            std::min(p_view.window_s, std::max(1.0, p_now + 1.0));
        p_t1 = std::max(width, p_now + LEAD * width);
        p_t0 = p_t1 - width;
    }
    else
    {
        p_t0 = p_view.start_s;
        p_t1 = p_view.start_s + p_view.window_s;
    }
}

// -----------------------------------------------------------------------------
//! Rows to draw, from the skills, the robots and the resources.
static std::vector<Row> rowsOf(App const& p_app)
{
    robotik::SimulatedMission const& mission = p_app.simulation->mission();
    robotik::SkillScheduler const& skills = mission.skills();
    robotik::ResourceManager const& resources = mission.cell().getResources();
    TimelineView const& view = p_app.ui.timeline;
    std::vector<Row> rows;
    std::vector<TreeFailure> const& failures =
        p_app.ui.timeline_memory.tree_failures;
    for (std::size_t i = 0; i < failures.size(); ++i)
    {
        rows.push_back({ RowKind::TreeFailure, i, failures[i].label, {} });
    }
    // Robots in the order of their first skill.
    std::vector<std::string> robots;
    for (robotik::SkillId id = 0; id < skills.size(); ++id)
    {
        std::string const& robot = robotOf(mission, id);
        if (std::ranges::find(robots, robot) == robots.end())
        {
            robots.push_back(robot);
        }
    }
    bool const headers = robots.size() > 1U;
    for (std::string const& robot : robots)
    {
        if (headers)
        {
            rows.push_back({ RowKind::Robot, 0, robot, robot });
            if (isFolded(view, robot))
            {
                continue;
            }
        }
        for (robotik::SkillId id = 0; id < skills.size(); ++id)
        {
            if (robotOf(mission, id) != robot ||
                (view.active_only &&
                 skills.state(id) == robotik::SkillState::Idle))
            {
                continue;
            }
            rows.push_back({ RowKind::Skill, id, skills.name(id), robot });
        }
    }
    if (resources.countResources() > 0U)
    {
        rows.push_back(
            { RowKind::Resources,
              0,
              "Resources (" + std::to_string(resources.countResources()) + ")",
              {} });
        if (view.resources_open)
        {
            for (robotik::ResourceId id = 0; id < resources.countResources();
                 ++id)
            {
                rows.push_back(
                    { RowKind::Resource, id, resources.getName(id), {} });
            }
        }
    }
    return rows;
}

// -----------------------------------------------------------------------------
//! @p_color with its alpha multiplied by @p_alpha.
static ImU32 faded(ImVec4 p_color, float p_alpha)
{
    p_color.w *= p_alpha;
    return ImGui::GetColorU32(p_color);
}

// -----------------------------------------------------------------------------
//! Left margin of the name of a row.
static float indentOf(Row const& p_row, bool p_robot_headers)
{
    switch (p_row.kind)
    {
        case RowKind::Skill:
            return p_robot_headers ? 18.0F : 4.0F;
        case RowKind::Resource:
            return 18.0F;
        case RowKind::TreeFailure:
        case RowKind::Robot:
        case RowKind::Resources:
            break;
    }
    return 4.0F;
}

// -----------------------------------------------------------------------------
//! Fill and outline of a phase of state @p_state.
static void
phaseColors(robotik::SkillState p_state, ImU32& p_fill, ImU32& p_line)
{
    ImVec4 color = ::colorOf(p_state);
    p_line = ImGui::GetColorU32(color);
    color.w = p_state == robotik::SkillState::Waiting ? 0.22F : 0.85F;
    p_fill = ImGui::GetColorU32(color);
}

// -----------------------------------------------------------------------------
//! A block from @p_x0 to @p_x1 with @p_text inside when it fits.
static void block(ImDrawList* p_draw,
                  float p_x0,
                  float p_x1,
                  float p_y,
                  float p_height,
                  ImU32 p_fill,
                  ImU32 p_line,
                  ImU32 p_text_color,
                  std::string const& p_text)
{
    float const x1 = std::max(p_x1, p_x0 + 3.0F);
    ImVec2 const a(p_x0, p_y + 3.0F);
    ImVec2 const b(x1, p_y + p_height - 3.0F);
    p_draw->AddRectFilled(a, b, p_fill, 3.0F);
    p_draw->AddRect(a, b, p_line, 3.0F);
    float const room = x1 - p_x0 - 8.0F;
    if (room > 12.0F && !p_text.empty())
    {
        p_draw->PushClipRect(a, b, true);
        p_draw->AddText(
            ImVec2(p_x0 + 4.0F,
                   p_y + (p_height - ImGui::GetTextLineHeight()) * 0.5F),
            p_text_color,
            p_text.c_str());
        p_draw->PopClipRect();
    }
}

// -----------------------------------------------------------------------------
//! Text color readable on a filled block.
static ImU32 inkOn(robotik::SkillState p_state)
{
    return p_state == robotik::SkillState::Waiting
               ? ImGui::GetColorU32(ImGuiCol_Text)
               : IM_COL32(20, 22, 25, 255);
}

// -----------------------------------------------------------------------------
//! Who holds each resource now, in one line.
static std::string holdersLine(robotik::SkillScheduler const& p_skills,
                               robotik::ResourceManager const& p_resources)
{
    std::string text;
    for (robotik::ResourceId id = 0; id < p_resources.countResources(); ++id)
    {
        std::string who;
        if (!p_resources.isAvailable(id))
        {
            who = "FAULT";
        }
        else if (p_resources.getOwner(id) != robotik::NO_OWNER)
        {
            who = skillOwnerName(p_skills, p_resources.getOwner(id));
        }
        else if (p_resources.countUsers(id) > 0U)
        {
            who = "shared by " + std::to_string(p_resources.countUsers(id));
        }
        if (who.empty())
        {
            continue;
        }
        text += text.empty() ? "" : " · ";
        text += p_resources.getName(id) + ": " + who;
    }
    return text.empty() ? std::string("all free") : text;
}

// -----------------------------------------------------------------------------
//! Buttons above the rows: follow, whole run, active only.
static void toolbar(TimelineView& p_view, double p_now)
{
    auto toggle = [](char const* p_label, bool p_on)
    {
        if (p_on)
        {
            ImGui::PushStyleColor(
                ImGuiCol_Button,
                ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        }
        bool const pressed = ImGui::SmallButton(p_label);
        if (p_on)
        {
            ImGui::PopStyleColor();
        }
        return pressed;
    };
    if (toggle("Follow", p_view.follow && !p_view.whole_run))
    {
        p_view.follow = true;
        p_view.whole_run = false;
    }
    ImGui::SetItemTooltip("The window ends at the present and moves with it "
                          "(double-click the rows).");
    ImGui::SameLine();
    if (toggle("Whole run", p_view.whole_run))
    {
        p_view.whole_run = !p_view.whole_run;
        p_view.follow = !p_view.whole_run;
    }
    ImGui::SetItemTooltip("From 0 to the present.");
    ImGui::SameLine();
    ImGui::TextDisabled(
        "%s",
        p_view.whole_run
            ? formatTime(std::max(p_now, 1.0), 1.0).c_str()
            : formatTime(p_view.window_s, p_view.window_s < 10.0 ? 0.5 : 1.0)
                  .c_str());
    ImGui::SameLine(0.0F, 16.0F);
    ImGui::Checkbox("Hide unused", &p_view.active_only);
    ImGui::SetItemTooltip("Hide the skills never requested since the start.");
    ImGui::SameLine();
    helpMarker("Wheel: zoom.\nDrag or Shift+wheel: move in time.\n"
               "Double-click: follow the present again.\n"
               "Click a phase: its details on the bottom line.\n"
               "Wheel over the names: scroll the rows.\n"
               "Click a robot or Resources: fold or unfold its rows.");
}

// -----------------------------------------------------------------------------
//! Time ruler: ticks, their times, the present and the time under the mouse.
static void ruler(TimeAxis const& p_axis,
                  double p_now,
                  double p_hover_t,
                  double& p_step)
{
    float const height = ImGui::GetTextLineHeight() + 6.0F;
    ImVec2 const at = ImGui::GetCursorScreenPos();
    float const full = ImGui::GetContentRegionAvail().x;
    ImDrawList* draw = ImGui::GetWindowDrawList();

    // The smallest step that leaves room for its label.
    double const span = p_axis.t1 - p_axis.t0;
    p_step = 3600.0;
    for (double const step : { 0.05,
                               0.1,
                               0.2,
                               0.5,
                               1.0,
                               2.0,
                               5.0,
                               10.0,
                               15.0,
                               30.0,
                               60.0,
                               120.0,
                               300.0,
                               600.0,
                               1800.0,
                               3600.0 })
    {
        if (static_cast<double>(p_axis.width) * step / span >= TICK_PX)
        {
            p_step = step;
            break;
        }
    }

    // The ticks and their times, cut to the axis.
    ImU32 const muted = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    draw->AddRectFilled(at,
                        ImVec2(at.x + full, at.y + height),
                        ImGui::GetColorU32(ImGuiCol_TableHeaderBg));
    draw->PushClipRect(ImVec2(p_axis.x, at.y),
                       ImVec2(p_axis.x + p_axis.width + 40.0F, at.y + height),
                       true);
    for (double t = std::floor(p_axis.t0 / p_step) * p_step; t <= p_axis.t1;
         t += p_step)
    {
        if (t < -1e-9)
        {
            continue;
        }
        float const x = xOf(p_axis, t);
        draw->AddLine(ImVec2(x, at.y + height - 5.0F),
                      ImVec2(x, at.y + height),
                      muted);
        draw->AddText(ImVec2(x + 3.0F, at.y + 2.0F),
                      muted,
                      formatTime(t, p_step).c_str());
    }

    // A mark for now, and the time under the mouse.
    ImU32 const text = ImGui::GetColorU32(ImGuiCol_Text);
    float const now_x = xOf(p_axis, p_now);
    draw->AddTriangleFilled(ImVec2(now_x - 5.0F, at.y + height - 6.0F),
                            ImVec2(now_x + 5.0F, at.y + height - 6.0F),
                            ImVec2(now_x, at.y + height),
                            text);
    if (p_hover_t >= 0.0)
    {
        std::string const label = formatTime(p_hover_t, 0.5);
        float const x = xOf(p_axis, p_hover_t);
        ImVec2 const size = ImGui::CalcTextSize(label.c_str());
        draw->AddRectFilled(ImVec2(x - 2.0F, at.y),
                            ImVec2(x + size.x + 6.0F, at.y + height),
                            ImGui::GetColorU32(ImGuiCol_PopupBg));
        draw->AddText(ImVec2(x + 2.0F, at.y + 2.0F), text, label.c_str());
    }

    // The time of the run, at the left, always visible.
    draw->PopClipRect();
    draw->AddText(ImVec2(at.x + 4.0F, at.y + 2.0F),
                  muted,
                  formatTime(p_now, 0.01).c_str());
    ImGui::Dummy(ImVec2(full, height));
}

// -----------------------------------------------------------------------------
//! Marks at the bottom of the ruler: plans, steps of the plan, faults, tree
//! failures, verdicts, in their colors. The mouse on a mark tells what
//! happened; a click selects the resource it is about. Call it just after
//! the ruler (its rectangle is the last item).
static void marks(App& p_app,
                  TimeAxis const& p_axis,
                  std::vector<RunEvent> const& p_events)
{
    ImVec2 const min = ImGui::GetItemRectMin();
    ImVec2 const max = ImGui::GetItemRectMax();
    ImVec2 const mouse = ImGui::GetIO().MousePos;
    bool const over = ImGui::IsWindowHovered() && mouse.y >= min.y &&
                      mouse.y <= max.y && mouse.x >= p_axis.x;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->PushClipRect(ImVec2(p_axis.x, min.y),
                       ImVec2(p_axis.x + p_axis.width, max.y),
                       true);
    std::string tip;
    RunEvent const* target = nullptr;
    for (RunEvent const& event : p_events)
    {
        if (event.time < p_axis.t0 || event.time > p_axis.t1)
        {
            continue;
        }
        float const x = xOf(p_axis, event.time);
        draw->AddRectFilled(ImVec2(x - 1.5F, max.y - 8.0F),
                            ImVec2(x + 1.5F, max.y - 1.0F),
                            ImGui::GetColorU32(event.color),
                            1.0F);
        if (over && std::abs(mouse.x - x) <= 4.0F)
        {
            char time[32];
            std::snprintf(time, sizeof time, "%.2f s  ", event.time);
            tip += (tip.empty() ? "" : "\n") + std::string(time) + event.text;
            target = event.item != SelectionKind::None ? &event : target;
        }
    }
    draw->PopClipRect();
    if (!tip.empty())
    {
        ImGui::SetTooltip("%s", tip.c_str());
        if (target != nullptr && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        {
            selectItem(p_app, target->item, target->name);
        }
    }
}

// -----------------------------------------------------------------------------
void sampleTimeline(App& p_app)
{
    if (!p_app.simulation)
    {
        return;
    }
    robotik::Simulation const& simulation = *p_app.simulation;
    TimelineMemory& memory = p_app.ui.timeline_memory;
    double const now = simulation.time().value();

    // The time went back: another run started, forget the last one.
    if (now + 1e-9 < memory.sampled)
    {
        memory = {};
    }
    if (memory.selected != NO_PHASE &&
        memory.selected >= simulation.mission().skills().trace().size())
    {
        memory.selected = NO_PHASE;
    }

    // The same step drawn again: nothing new to note.
    if (now == memory.sampled)
    {
        return;
    }
    memory.sampled = now;

    // Resource faults: the manager knows only the present.
    robotik::ResourceManager const& resources =
        simulation.cell().getResources();
    for (robotik::ResourceId id = 0; id < resources.countResources(); ++id)
    {
        auto open = std::ranges::find_if(
            memory.faults,
            [id](FaultSpan const& p_span) noexcept
            { return p_span.open && p_span.resource == id; });
        if (!resources.isAvailable(id))
        {
            if (open == memory.faults.end())
            {
                memory.faults.push_back({ id, now, now, true });
            }
            else
            {
                open->end = now;
            }
        }
        else if (open != memory.faults.end())
        {
            open->end = now;
            open->open = false;
        }
    }

    // Steps of the plan: the executor keeps their state, not their time.
    if (robotik::PlanExecutor const* executor =
            simulation.mission().getDiagnostics().planner)
    {
        std::vector<robotik::StepStatus> const& status = executor->steps();
        std::vector<robotik::GroundAction> const& plan = executor->plan();
        if (executor->history().size() != memory.plans ||
            memory.step_seen.size() != status.size())
        {
            memory.plans = executor->history().size();
            memory.step_seen.assign(
                status.size(), static_cast<int>(robotik::StepStatus::Pending));
        }
        for (std::size_t i = 0; i < status.size() && i < plan.size(); ++i)
        {
            int const now_status = static_cast<int>(status[i]);
            if (now_status == memory.step_seen[i])
            {
                continue;
            }
            memory.step_seen[i] = now_status;
            if (status[i] == robotik::StepStatus::Pending)
            {
                continue;
            }
            memory.steps.push_back(
                { now,
                  memory.plans,
                  i + 1U,
                  robotik::toString(
                      robotik::Atom{ plan[i].name, plan[i].args }),
                  status[i] == robotik::StepStatus::Skipped,
                  status[i] == robotik::StepStatus::Failed });
        }
    }

    // Tree failures: the first time a control node is seen failed.
    bt::Tree const* tree = simulation.mission().getDiagnostics().tree;
    if (tree != memory.tree)
    {
        memory.tree_failures.clear();
        memory.tree = tree;
    }
    if (tree == nullptr || !tree->hasRoot())
    {
        memory.tree_failures.clear();
        return;
    }

    // Walk the tree from its root, and note the control nodes that failed
    // now.
    std::vector<std::string> labels;
    std::vector<bt::Node const*> stack{ &tree->getRoot() };
    while (!stack.empty())
    {
        bt::Node const* node = stack.back();
        stack.pop_back();
        auto const* composite = dynamic_cast<bt::Composite const*>(node);
        auto const* decorator = dynamic_cast<bt::Decorator const*>(node);
        if ((composite != nullptr || decorator != nullptr) &&
            node->status() == bt::Status::FAILURE)
        {
            std::string label = node->typeName();
            if (!node->name.empty())
            {
                label += ' ';
                label += node->name;
            }
            labels.push_back(std::move(label));
        }
        if (composite != nullptr)
        {
            for (std::size_t i = composite->childIndices().size(); i > 0U; --i)
            {
                stack.push_back(&composite->childAt(i - 1U));
            }
        }
        else if (decorator != nullptr && decorator->hasChild())
        {
            stack.push_back(&decorator->childNode());
        }
        else if (bt::Node const* nested = subtreeRoot(*node))
        {
            stack.push_back(nested);
        }
    }

    // A failure seen before keeps its first time.
    std::vector<TreeFailure> next;
    next.reserve(labels.size());
    for (std::string const& label : labels)
    {
        auto const known =
            std::ranges::find_if(memory.tree_failures,
                                 [&](TreeFailure const& p_mark) noexcept
                                 { return p_mark.label == label; });
        next.push_back(known == memory.tree_failures.end()
                           ? TreeFailure{ label, now }
                           : *known);
    }
    memory.tree_failures = std::move(next);
}

// -----------------------------------------------------------------------------
void timelinePanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Timeline, "Timeline"))
    {
        ImGui::End();
        return;
    }
    timelineView(p_app);
    ImGui::End();
}

// ****************************************************************************
//! The rows of the Timeline during one frame: their geometry, and what is
//! drawn on them. Each method draws one thing, or reads the mouse.
// ****************************************************************************
struct Rows
{
    //! Draws the backgrounds and the names, and answers the clicks on them.
    void drawNames();
    //! Makes the lanes catch the mouse: its clicks, drags and wheel act on the
    //! time axis.
    void takeMouse();
    //! Vertical lines on the ticks of the ruler, @p p_step seconds apart.
    void drawGrid(double p_step) const;
    //! Tree failures: from the first sight to the present.
    void drawTreeFailures() const;
    //! Skill phases, also of the robots folded into their header.
    void drawPhases();
    //! Resources: held by the running phases of the skills needing them.
    void drawHolders();
    //! Faults over the resource rows, or as marks on their header.
    void drawFaults() const;
    //! The present, and the time under the mouse.
    void drawCursors() const;
    //! Mouse on the lanes: wheel zoom, drag and Shift+wheel move, a click
    //! selects a phase, a double-click follows the present again.
    void navigate();

    App& app;
    robotik::SimulatedMission const& mission;
    robotik::SkillScheduler const& skills;
    robotik::ResourceManager const& resources;
    std::span<robotik::SkillRun const> trace;
    TimelineView& view;
    TimelineMemory& memory;
    std::vector<Row> const& rows;
    TimeAxis const& axis;
    double now;     //!< The present (s).
    double pointed; //!< Time under the mouse (s), negative: none.
    float row_h;    //!< Height of a row.
    float label_w;  //!< Width of the names.
    float full_w;   //!< Width of the names and the lanes.
    bool grouped;   //!< The skills stand under the header of their robot.

    ImDrawList* draw = ImGui::GetWindowDrawList();
    ImVec2 origin = ImGui::GetCursorScreenPos();
    ImVec2 mouse = ImGui::GetIO().MousePos;
    float height = static_cast<float>(rows.size()) * row_h;
    ImU32 muted = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    ImU32 text = ImGui::GetColorU32(ImGuiCol_Text);
    ImU32 red = ImGui::GetColorU32(RED);

    //! Last phase of each skill.
    std::vector<std::size_t> last = lastPhases(trace, skills.size());
    //! Where each row stands on the screen, negative: not shown.
    std::vector<float> skill_y = std::vector<float>(skills.size(), -1.0F);
    std::vector<float> resource_y =
        std::vector<float>(resources.countResources(), -1.0F);
    std::vector<std::pair<std::string, float>> folded_y = {};
    float resources_y = -1.0F;

    std::size_t hovered = NO_PHASE; //!< Phase under the mouse.
    bool on_lanes = false;          //!< The mouse is on the lanes.
    bool dragging = false;          //!< Its button was pressed there.
    bool released = false;          //!< Its button was just released.

private:

    // -----------------------------------------------------------------------------
    [[nodiscard]] float yOf(std::size_t p_row) const
    {
        return origin.y + static_cast<float>(p_row) * row_h;
    }
    // -----------------------------------------------------------------------------
    //! @return Top of a text in the middle of the row at @p p_y.
    [[nodiscard]] float textY(float p_y) const
    {
        return p_y + (row_h - ImGui::GetTextLineHeight()) * 0.5F;
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] bool isVisible(double p_start, double p_end) const
    {
        return p_end >= axis.t0 && p_start <= axis.t1;
    }
    // -----------------------------------------------------------------------------
    //! @return True when the mouse is on a block, or near a very short one.
    [[nodiscard]] bool isHit(float p_x0, float p_x1, float p_y) const
    {
        return on_lanes && mouse.y >= p_y && mouse.y < p_y + row_h &&
               mouse.x >= p_x0 - 2.0F &&
               mouse.x <= std::max(p_x1, p_x0 + 3.0F) + 2.0F;
    }
    // -----------------------------------------------------------------------------
    //! @return End of a phase of the trace.
    [[nodiscard]] double endOf(std::size_t p_phase) const
    {
        robotik::SkillRun const& run = trace[p_phase];
        return phaseEnd(skills, run, last[run.skill] == p_phase, now);
    }
    [[nodiscard]] bool isChosen(Row const& p_row) const;
    [[nodiscard]] ImU32 colorOf(Row const& p_row) const;
    //! @return Where the phases of a skill go: its row, or the header of its
    //! folded robot; negative when neither is shown.
    [[nodiscard]] float laneOf(robotik::SkillId p_skill) const;
    void drawName(Row const& p_row, std::size_t p_index);
    void click(Row const& p_row, bool p_on_arrow);
    //! Remembers where a row stands.
    void place(Row const& p_row, float p_y);
    //! The window of time stops where it is, and may be moved.
    void freeze();
    void zoom(float p_wheel);
};

// -----------------------------------------------------------------------------
bool Rows::isChosen(Row const& p_row) const
{
    switch (p_row.kind)
    {
        case RowKind::Skill:
            return isSelected(app, SelectionKind::Skill, p_row.label);
        case RowKind::Resource:
            return isSelected(app, SelectionKind::Resource, p_row.label);
        case RowKind::Robot:
            return isSelected(app, SelectionKind::Robot, p_row.robot);
        case RowKind::Resources:
        case RowKind::TreeFailure:
            return false;
    }
    return false;
}

// -----------------------------------------------------------------------------
ImU32 Rows::colorOf(Row const& p_row) const
{
    if (p_row.kind == RowKind::Skill)
    {
        return ImGui::GetColorU32(::colorOf(
            skills.state(static_cast<robotik::SkillId>(p_row.index))));
    }
    bool const failed =
        p_row.kind == RowKind::TreeFailure ||
        (p_row.kind == RowKind::Resource &&
         !resources.isAvailable(static_cast<robotik::ResourceId>(p_row.index)));
    return failed ? red : text;
}

// -----------------------------------------------------------------------------
void Rows::click(Row const& p_row, bool p_on_arrow)
{
    switch (p_row.kind)
    {
        case RowKind::Robot:
            // The arrow folds a robot; its name selects it.
            if (p_on_arrow)
            {
                toggleFolded(view, p_row.robot);
            }
            else
            {
                selectItem(app, SelectionKind::Robot, p_row.robot);
            }
            break;
        case RowKind::Resources:
            view.resources_open = !view.resources_open;
            break;
        case RowKind::Resource:
            selectItem(app, SelectionKind::Resource, p_row.label);
            break;
        case RowKind::Skill:
            selectItem(app, SelectionKind::Skill, p_row.label);
            memory.selected = last[p_row.index];
            break;
        case RowKind::TreeFailure:
            break;
    }
}

// -----------------------------------------------------------------------------
void Rows::place(Row const& p_row, float p_y)
{
    switch (p_row.kind)
    {
        case RowKind::Skill:
            skill_y[p_row.index] = p_y;
            break;
        case RowKind::Resource:
            resource_y[p_row.index] = p_y;
            break;
        case RowKind::Robot:
            if (isFolded(view, p_row.robot))
            {
                folded_y.emplace_back(p_row.robot, p_y);
            }
            break;
        case RowKind::Resources:
            resources_y = p_y;
            break;
        case RowKind::TreeFailure:
            break;
    }
}

// -----------------------------------------------------------------------------
void Rows::drawName(Row const& p_row, std::size_t p_index)
{
    float const y = yOf(p_index);
    ImVec2 const a(origin.x, y);
    ImVec2 const b(origin.x + full_w, y + row_h);
    bool const header =
        p_row.kind == RowKind::Robot || p_row.kind == RowKind::Resources;
    if (header || p_index % 2U == 1U)
    {
        draw->AddRectFilled(a,
                            b,
                            ImGui::GetColorU32(header
                                                   ? ImGuiCol_TableHeaderBg
                                                   : ImGuiCol_TableRowBgAlt));
    }
    if (isChosen(p_row))
    {
        draw->AddRectFilled(a, b, ImGui::GetColorU32(ImGuiCol_Header));
    }
    float indent = indentOf(p_row, grouped);
    if (header)
    {
        bool const open = p_row.kind == RowKind::Robot
                              ? !isFolded(view, p_row.robot)
                              : view.resources_open;
        ImGui::RenderArrow(draw,
                           ImVec2(origin.x + indent, textY(y)),
                           text,
                           open ? ImGuiDir_Down : ImGuiDir_Right,
                           0.7F);
        indent += 14.0F;
    }
    draw->PushClipRect(a, ImVec2(axis.x - 4.0F, y + row_h), true);
    draw->AddText(ImVec2(origin.x + indent, textY(y)),
                  colorOf(p_row),
                  p_row.label.c_str());
    draw->PopClipRect();
    ImGui::SetCursorScreenPos(a);
    ImGui::PushID(static_cast<int>(p_index));
    if (ImGui::InvisibleButton("name", ImVec2(label_w - 4.0F, row_h)))
    {
        click(p_row, mouse.x < a.x + indent);
    }
    if (p_row.kind == RowKind::Skill && ImGui::IsItemHovered())
    {
        ImGui::SetTooltip(
            "%s · %s\n%s",
            p_row.label.c_str(),
            robotik::toString(
                skills.state(static_cast<robotik::SkillId>(p_row.index))),
            p_row.robot.empty() ? "" : ("robot: " + p_row.robot).c_str());
    }
    ImGui::PopID();
}

// -----------------------------------------------------------------------------
void Rows::drawNames()
{
    for (std::size_t r = 0; r < rows.size(); ++r)
    {
        drawName(rows[r], r);
        place(rows[r], yOf(r));
    }
}

// -----------------------------------------------------------------------------
void Rows::takeMouse()
{
    ImGui::SetCursorScreenPos(ImVec2(axis.x, origin.y));
    ImGui::InvisibleButton("lanes", ImVec2(axis.width, std::max(height, 1.0F)));
    on_lanes = ImGui::IsItemHovered();
    dragging = ImGui::IsItemActive();
    released = ImGui::IsItemDeactivated();
}

// -----------------------------------------------------------------------------
void Rows::drawGrid(double p_step) const
{
    ImU32 const grid = ImGui::GetColorU32(ImGuiCol_Separator, 0.30F);
    for (double t = std::floor(axis.t0 / p_step) * p_step; t <= axis.t1;
         t += p_step)
    {
        if (t >= -1e-9)
        {
            float const x = xOf(axis, t);
            draw->AddLine(
                ImVec2(x, origin.y), ImVec2(x, origin.y + height), grid);
        }
    }
}

// -----------------------------------------------------------------------------
void Rows::drawTreeFailures() const
{
    for (std::size_t r = 0; r < rows.size(); ++r)
    {
        if (rows[r].kind == RowKind::TreeFailure)
        {
            TreeFailure const& failure = memory.tree_failures[rows[r].index];
            block(draw,
                  xOf(axis, failure.time),
                  xOf(axis, now),
                  yOf(r),
                  row_h,
                  faded(RED, 0.5F),
                  red,
                  text,
                  "failed");
        }
    }
}

// -----------------------------------------------------------------------------
float Rows::laneOf(robotik::SkillId p_skill) const
{
    if (skill_y[p_skill] >= 0.0F)
    {
        return skill_y[p_skill];
    }
    std::string const& robot = robotOf(mission, p_skill);
    auto const at = std::ranges::find(
        folded_y, robot, &std::pair<std::string, float>::first);
    return at == folded_y.end() ? -1.0F : at->second;
}

// -----------------------------------------------------------------------------
void Rows::drawPhases()
{
    for (std::size_t i = 0; i < trace.size(); ++i)
    {
        robotik::SkillRun const& run = trace[i];
        double const end = endOf(i);
        float const y =
            isVisible(run.start.value(), end) ? laneOf(run.skill) : -1.0F;
        if (y < 0.0F)
        {
            continue;
        }
        float const x0 = xOf(axis, run.start.value());
        float const x1 = xOf(axis, end);
        bool const selected = i == memory.selected;
        ImU32 fill = 0;
        ImU32 line = 0;
        phaseColors(run.state, fill, line);
        block(draw,
              x0,
              x1,
              y,
              row_h,
              fill,
              selected ? text : line,
              inkOn(run.state),
              phaseText(skills, resources, run));
        if (selected)
        {
            draw->AddRect(
                ImVec2(x0 - 1.0F, y + 2.0F),
                ImVec2(std::max(x1, x0 + 3.0F) + 1.0F, y + row_h - 2.0F),
                text,
                3.0F,
                0,
                2.0F);
        }
        if (isHit(x0, x1, y))
        {
            hovered = i;
        }
    }
}

// -----------------------------------------------------------------------------
void Rows::drawHolders()
{
    for (std::size_t i = 0; i < trace.size(); ++i)
    {
        robotik::SkillRun const& run = trace[i];
        double const start = run.start.value();
        double const end = endOf(i);
        if (run.state == robotik::SkillState::Waiting || end <= start ||
            !isVisible(start, end))
        {
            continue;
        }
        for (robotik::ResourceRequirement const& need :
             skills.description(run.skill).resources)
        {
            float const y = resource_y[need.id];
            if (y < 0.0F)
            {
                continue;
            }
            ImVec4 const color =
                need.access == robotik::Access::Shared ? BLUE : ORANGE;
            float const x0 = xOf(axis, start);
            float const x1 = xOf(axis, end);
            block(draw,
                  x0,
                  x1,
                  y,
                  row_h,
                  faded(color, 0.55F),
                  ImGui::GetColorU32(color),
                  IM_COL32(20, 22, 25, 255),
                  skills.name(run.skill));
            if (isHit(x0, x1, y))
            {
                hovered = i;
            }
        }
    }
    // Who holds what now, on the folded header of the resources.
    if (resources_y >= 0.0F && !view.resources_open)
    {
        draw->AddText(ImVec2(axis.x + 6.0F, textY(resources_y)),
                      muted,
                      holdersLine(skills, resources).c_str());
    }
}

// -----------------------------------------------------------------------------
void Rows::drawFaults() const
{
    for (FaultSpan const& span : memory.faults)
    {
        bool const thin = resource_y[span.resource] < 0.0F;
        float const y = thin ? resources_y : resource_y[span.resource];
        if (y < 0.0F || !isVisible(span.start, span.end))
        {
            continue;
        }
        float const x0 = xOf(axis, span.start);
        float const x1 = std::max(xOf(axis, span.end), x0 + 3.0F);
        if (thin)
        {
            draw->AddRectFilled(ImVec2(x0, y + row_h - 5.0F),
                                ImVec2(x1, y + row_h - 2.0F),
                                red);
        }
        else
        {
            block(draw, x0, x1, y, row_h, faded(RED, 0.7F), red, text, "fault");
        }
        if (on_lanes && mouse.y >= y && mouse.y < y + row_h && mouse.x >= x0 &&
            mouse.x <= x1)
        {
            ImGui::SetTooltip("%s in fault from %.2f s%s",
                              resources.getName(span.resource).c_str(),
                              span.start,
                              span.open ? " (still)" : "");
        }
    }
}

// -----------------------------------------------------------------------------
void Rows::drawCursors() const
{
    auto const line = [this](double p_time, ImU32 p_color, float p_thickness)
    {
        float const x = xOf(axis, p_time);
        draw->AddLine(ImVec2(x, origin.y),
                      ImVec2(x, origin.y + height),
                      p_color,
                      p_thickness);
    };
    line(now, text, 1.5F);
    if (pointed >= 0.0)
    {
        line(pointed, muted, 1.0F);
    }
}

// -----------------------------------------------------------------------------
void Rows::freeze()
{
    view.follow = false;
    view.whole_run = false;
    view.start_s = axis.t0;
    view.window_s = axis.t1 - axis.t0;
}

// -----------------------------------------------------------------------------
void Rows::zoom(float p_wheel)
{
    double const width = axis.t1 - axis.t0;
    double const next =
        std::clamp(width * std::pow(0.8, p_wheel), MIN_WINDOW_S, MAX_WINDOW_S);
    if (!view.follow || view.whole_run)
    {
        // The time under the mouse stays under it.
        double const t = timeAt(axis, mouse.x);
        freeze();
        view.start_s = t - (t - axis.t0) * next / width;
    }
    view.window_s = next;
}

// -----------------------------------------------------------------------------
void Rows::navigate()
{
    ImGuiIO const& io = ImGui::GetIO();
    auto const pan = [this](float p_pixels)
    {
        freeze();
        view.start_s -= static_cast<double>(p_pixels) * (axis.t1 - axis.t0) /
                        static_cast<double>(axis.width);
    };
    if (on_lanes && io.MouseWheel != 0.0F && !io.KeyShift)
    {
        zoom(io.MouseWheel);
    }
    float const wheel =
        (io.MouseWheelH + (io.KeyShift ? io.MouseWheel : 0.0F)) * 60.0F;
    if (on_lanes && wheel != 0.0F)
    {
        pan(wheel);
    }
    if (dragging && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 3.0F) &&
        io.MouseDelta.x != 0.0F)
    {
        pan(io.MouseDelta.x);
    }
    if (!view.follow && !view.whole_run)
    {
        view.start_s =
            std::clamp(view.start_s, -0.5 * view.window_s, std::max(now, 0.0));
    }
    if (released && io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Left] < 9.0F)
    {
        memory.selected = hovered;
        if (hovered != NO_PHASE)
        {
            selectItem(
                app, SelectionKind::Skill, skills.name(trace[hovered].skill));
        }
    }
    if (on_lanes && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
    {
        view.follow = true;
        view.whole_run = false;
    }
    // Wheel over the names scrolls the rows.
    if (ImGui::IsWindowHovered() && !on_lanes && io.MouseWheel != 0.0F)
    {
        ImGui::SetScrollY(ImGui::GetScrollY() - io.MouseWheel * row_h * 3.0F);
    }
}

// -----------------------------------------------------------------------------
void timelineView(App& p_app)
{
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        return;
    }
    robotik::Simulation const& simulation = *p_app.simulation;
    robotik::SimulatedMission const& mission = simulation.mission();
    TimelineView& view = p_app.ui.timeline;
    TimelineMemory& memory = p_app.ui.timeline_memory;
    double const now = simulation.time().value();

    toolbar(view, now);
    std::vector<Row> const rows = rowsOf(p_app);

    // Geometry shared by the ruler and the rows.
    float const row_h = ImGui::GetTextLineHeight() + 9.0F;
    bool const grouped = std::ranges::any_of(
        rows,
        [](Row const& p_row) noexcept { return p_row.kind == RowKind::Robot; });
    float label_w = 110.0F;
    for (Row const& row : rows)
    {
        label_w = std::max(label_w,
                           ImGui::CalcTextSize(row.label.c_str()).x +
                               indentOf(row, grouped) + 30.0F);
    }
    float const full_w = ImGui::GetContentRegionAvail().x;
    label_w = std::min(label_w, std::max(110.0F, full_w * 0.35F));
    TimeAxis axis;
    timeWindow(view, now, axis.t0, axis.t1);
    axis.x = ImGui::GetCursorScreenPos().x + label_w;
    axis.width = std::max(full_w - label_w - ImGui::GetStyle().ScrollbarSize,
                          20.0F);

    // The time under the mouse, from the previous frame's rows rectangle.
    ImVec2 const mouse = ImGui::GetIO().MousePos;
    double pointed = -1.0;
    if (ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows) &&
        mouse.y >= ImGui::GetCursorScreenPos().y && mouse.x >= axis.x &&
        mouse.x <= axis.x + axis.width)
    {
        pointed = std::max(timeAt(axis, mouse.x), 0.0);
    }
    double step = 1.0;
    ruler(axis, now, pointed, step);
    marks(p_app, axis, runEvents(p_app, false));

    // Rows, scrolled vertically; the line of details stays below them.
    float const footer = ImGui::GetTextLineHeightWithSpacing() + 4.0F;
    ImVec2 const child(0.0F,
                       std::max(ImGui::GetContentRegionAvail().y - footer,
                                row_h * 2.0F));
    std::size_t hovered = NO_PHASE;
    if (ImGui::BeginChild("rows",
                          child,
                          ImGuiChildFlags_None,
                          ImGuiWindowFlags_NoScrollWithMouse))
    {
        Rows lanes{ .app = p_app,
                    .mission = mission,
                    .skills = mission.skills(),
                    .resources = mission.cell().getResources(),
                    .trace = mission.skills().trace(),
                    .view = view,
                    .memory = memory,
                    .rows = rows,
                    .axis = axis,
                    .now = now,
                    .pointed = pointed,
                    .row_h = row_h,
                    .label_w = label_w,
                    .full_w = full_w,
                    .grouped = grouped };
        lanes.drawNames();
        lanes.takeMouse();
        lanes.draw->PushClipRect(
            ImVec2(axis.x, lanes.origin.y),
            ImVec2(axis.x + axis.width, lanes.origin.y + lanes.height),
            true);
        lanes.drawGrid(step);
        lanes.drawTreeFailures();
        lanes.drawPhases();
        lanes.drawHolders();
        lanes.drawFaults();
        lanes.drawCursors();
        lanes.draw->PopClipRect();
        hovered = lanes.hovered;
        if (hovered != NO_PHASE)
        {
            ImGui::SetTooltip("%s", phaseSentence(simulation, hovered).c_str());
        }
        lanes.navigate();
        ImGui::SetCursorScreenPos(lanes.origin);
        ImGui::Dummy(
            ImVec2(full_w - ImGui::GetStyle().ScrollbarSize, lanes.height));
    }
    ImGui::EndChild();

    // One line of details: the phase hovered or clicked, else the moment.
    std::size_t const phase = hovered != NO_PHASE ? hovered : memory.selected;
    std::string const line =
        phase != NO_PHASE
            ? phaseSentence(simulation, phase)
            : momentSentence(simulation, pointed >= 0.0 ? pointed : now);
    ImGui::TextUnformatted(line.c_str());
}
