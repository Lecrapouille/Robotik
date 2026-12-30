// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
#include "UI/Ui.hpp"

#include "RobotIK/Robot/Actuators.hpp"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string>

static constexpr double DEGREES = 180.0 / std::numbers::pi;

//! Limits and display units of one joint.
struct JointInfo
{
    bool linear = false;
    double lower = 0.0;
    double upper = 0.0;
    double velocity = std::numeric_limits<double>::infinity();
    double effort = std::numeric_limits<double>::infinity();
    bool bounded = false;
    //! SI value to display value: degrees for angles, metres for lengths.
    double unit = 1.0;
    char const* position_unit = "m";
    char const* velocity_unit = "m/s";
    char const* accel_unit = "m/s²";
    char const* effort_unit = "N";
};

// -----------------------------------------------------------------------------
//! Limits and units of one joint, ready for the table.
static JointInfo infoOf(robotik::JointSet const& p_joints,
                        robotik::JointId p_id)
{
    JointInfo info;
    info.linear = p_joints.isPrismatic(p_id);
    if (info.linear)
    {
        auto const limits = p_joints.getLimits(p_joints.requirePrismatic(p_id));
        info.lower = limits.lower.value();
        info.upper = limits.upper.value();
        info.velocity = limits.velocity.value();
        info.effort = limits.effort.value();
        info.bounded = robotik::isBounded(limits);
        return info;
    }
    auto const limits = p_joints.getLimits(p_joints.requireRevolute(p_id));
    info.lower = limits.lower.value();
    info.upper = limits.upper.value();
    info.velocity = limits.velocity.value();
    info.effort = limits.effort.value();
    info.bounded = robotik::isBounded(limits);
    info.unit = DEGREES;
    info.position_unit = "°";
    info.velocity_unit = "°/s";
    info.accel_unit = "°/s²";
    info.effort_unit = "N·m";
    return info;
}

// -----------------------------------------------------------------------------
//! The value when it is finite and positive, otherwise the fallback.
//! Jogs a joint of the table by @p_delta in its own unit (rad or m): the
//! table walks all joints by index, the pendant wants the typed handle.
static void jogJoint(robotik::TeachPendant& p_pendant,
                     robotik::Robot& p_robot,
                     robotik::JointId p_id,
                     double p_delta)
{
    robotik::JointSet const& joints = p_robot.getJoints();
    if (joints.getType(p_id) == robotik::JointType::Prismatic)
    {
        p_pendant.jogJoint(
            p_robot, joints.requirePrismatic(p_id), robotik::Length(p_delta));
    }
    else
    {
        p_pendant.jogJoint(
            p_robot, joints.requireRevolute(p_id), robotik::Radians(p_delta));
    }
}

// -----------------------------------------------------------------------------
static double finiteOr(double p_value, double p_fallback)
{
    return std::isfinite(p_value) && p_value > 0.0 ? p_value : p_fallback;
}

// -----------------------------------------------------------------------------
//! Robot name, model and joint count.
static void header(App& p_app)
{
    robotik::RoboticCell const& cell = p_app.simulation->cell();
    if (cell.robots().size() > 1U)
    {
        // Several robots: no implicit one, the operator chooses which one
        // the Joints, Teach Pendant and Cameras panels show.
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 8.0F);
        if (ImGui::BeginCombo("##robot", p_app.ui.robot.c_str()))
        {
            for (robotik::Robot const* other : cell.robots())
            {
                bool const chosen = other->getId() == p_app.ui.robot;
                if (ImGui::Selectable(other->getId().c_str(), chosen) &&
                    !chosen)
                {
                    p_app.ui.robot = other->getId();
                    p_app.history.clear();
                    p_app.ui.plotted.assign(
                        other->getJoints().countJoints(), false);
                    if (!p_app.ui.plotted.empty())
                        p_app.ui.plotted.front() = true;
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SetItemTooltip("Robot shown by the Joints, Teach Pendant and "
                              "Cameras panels.");
        ImGui::SameLine();
    }
    robotik::Robot& robot = shownRobot(p_app);
    robotik::EntityDesc const* entity =
        robotik::findEntity(p_app.simulation->scenario().cell, robot.getId());
    ImGui::TextUnformatted(robot.getName().c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("%zu joints", robot.getJoints().countJoints());
    ImGui::SetItemTooltip(
        "%s", entity != nullptr ? entity->model_ref.c_str() : "");

    // Who moves the robot: the mission, or the operator.
    bool const rl = p_app.owns_clock;
    ImGui::BeginDisabled(rl);
    bool manual = p_app.teach.manual;
    ImGui::PushStyleColor(ImGuiCol_Button,
                          !manual
                              ? ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive)
                              : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
    if (ImGui::Button("SimulatedMission drives") && manual)
    {
        p_app.teach.manual = false;
        p_app.simulation->mission().suspend(false);
        p_app.teach.player.stop(robot);
    }
    ImGui::PopStyleColor();
    ImGui::SameLine(0.0F, 0.0F);
    ImGui::PushStyleColor(ImGuiCol_Button,
                          manual ? ImVec4(0.55F, 0.38F, 0.10F, 1.0F)
                                 : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
    if (ImGui::Button("Manual") && !manual)
    {
        takeArm(p_app);
    }
    ImGui::PopStyleColor();
    ImGui::SetItemTooltip("Take the robot: the mission is suspended and the "
                          "robot moves even when paused. Dragging a joint "
                          "position (Ctrl+click to type it) also takes it.");
    ImGui::EndDisabled();
    // Said only when it is not the usual case: the mission drives.
    if (rl || manual)
    {
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(ORANGE,
                           rl ? "the RL plugin drives" : "mission suspended");
    }

    // Tool and gripper on one line.
    std::string const tool = robot.getTool();
    if (!tool.empty())
    {
        robotik::Pose const pose = robot.requireFramePose(tool);
        ImGui::TextDisabled("%s  x %.3f  y %.3f  z %.3f m",
                            tool.c_str(),
                            pose.position.x,
                            pose.position.y,
                            pose.position.z);
    }
    if (auto const* gripper =
            robot.getActuators().findFirst<robotik::VacuumGripper>())
    {
        if (!tool.empty())
        {
            ImGui::SameLine(0.0F, 12.0F);
        }
        if (gripper->isHolding())
        {
            // The truth, and what the program says it took when it differs.
            std::string const truth =
                compages::world::Entity(
                    p_app.simulation->cell().getWorld(),
                    p_app.simulation->cell().held(*gripper))
                    .name();
            std::string const& label = gripper->getLabel();
            if (label.empty() || label == truth)
            {
                ImGui::TextColored(ORANGE, "vacuum holds %s", truth.c_str());
            }
            else
            {
                ImGui::TextColored(ORANGE,
                                   "vacuum holds %s (labelled %s)",
                                   truth.c_str(),
                                   label.c_str());
            }
        }
        else
        {
            ImGui::TextDisabled(gripper->isSuctionOn() ? "vacuum on, empty"
                                                       : "vacuum off");
        }
    }
}

// -----------------------------------------------------------------------------
//! Slider and numeric field of one joint position.
static void
positionCell(App& p_app, robotik::JointId p_id, JointInfo const& p_info)
{
    robotik::Robot& robot = shownRobot(p_app);
    robotik::JointSet& joints = robot.getJoints();
    double const position = joints.getPosition(p_id);
    bool const commanded = robotik::isPositionMode(joints.getMode(p_id));
    double const target = commanded ? joints.getTarget(p_id) : position;
    double const lower =
        p_info.bounded ? p_info.lower : position - std::numbers::pi;
    double const upper =
        p_info.bounded ? p_info.upper : position + std::numbers::pi;
    char label[48];
    std::snprintf(label,
                  sizeof label,
                  p_info.linear ? "%.3f %s" : "%.1f%s",
                  position * p_info.unit,
                  p_info.position_unit);
    if (!p_app.owns_clock)
    {
        // The bar is the command: dragging it, or Ctrl+click to type a value,
        // takes the robot from the mission (Manual mode).
        double const shown = p_app.teach.manual ? target : position;
        float value = static_cast<float>(shown * p_info.unit);
        ImGui::SetNextItemWidth(-1.0F);
        if (ImGui::SliderFloat("##target",
                               &value,
                               static_cast<float>(lower * p_info.unit),
                               static_cast<float>(upper * p_info.unit),
                               label,
                               ImGuiSliderFlags_AlwaysClamp))
        {
            takeArm(p_app);
            double const from =
                robotik::isPositionMode(joints.getMode(p_id))
                    ? joints.getTarget(p_id)
                    : joints.getPosition(p_id);
            jogJoint(p_app.teach.pendant,
                     robot,
                     p_id,
                     static_cast<double>(value) / p_info.unit - from);
        }
    }
    else
    {
        bool const off = joints.getMode(p_id) == robotik::JointMode::Disabled;
        rangeBar(
            position, lower, upper, target, commanded, label, off ? RED : BLUE);
    }
    if (ImGui::BeginItemTooltip())
    {
        ImGui::Text(
            "position %.4f %s", position * p_info.unit, p_info.position_unit);
        if (!p_app.owns_clock)
        {
            ImGui::TextDisabled("Drag, or Ctrl+click to type a value.");
        }
        if (commanded)
        {
            ImGui::Text("target   %.4f %s  (orange tick)",
                        target * p_info.unit,
                        p_info.position_unit);
        }
        else
        {
            ImGui::TextUnformatted(joints.getMode(p_id) ==
                                           robotik::JointMode::Disabled
                                       ? "not commanded"
                                       : "velocity or effort mode");
        }
        if (!p_info.bounded)
        {
            ImGui::TextDisabled("no position limit");
        }
        ImGui::EndTooltip();
    }
}

// -----------------------------------------------------------------------------
//! One end of the range of a joint, or a dash when it turns without end.
static void limitCell(JointInfo const& p_info, double p_limit)
{
    ImGui::TableNextColumn();
    ImGui::AlignTextToFramePadding();
    if (p_info.bounded)
    {
        ImGui::TextDisabled(p_info.linear ? "%.3f" : "%.0f°",
                            p_limit * p_info.unit);
    }
    else
    {
        ImGui::TextDisabled("-");
    }
}

// -----------------------------------------------------------------------------
//! A signed measure as a bar from its middle, with its limit when it has one.
static void measureCell(double p_value,
                        double p_limit,
                        double p_unit,
                        char const* p_unit_name,
                        ImVec4 const& p_color)
{
    ImGui::TableNextColumn();
    char label[64];
    if (std::isfinite(p_limit))
    {
        std::snprintf(label,
                      sizeof label,
                      "%.1f / %.0f %s",
                      p_value * p_unit,
                      p_limit * p_unit,
                      p_unit_name);
    }
    else
    {
        std::snprintf(
            label, sizeof label, "%.1f %s", p_value * p_unit, p_unit_name);
    }
    // Without a limit, the bar is full at the value itself (at least 1).
    double const range = finiteOr(p_limit, std::max(std::abs(p_value), 1.0));
    rangeBar(p_value, -range, range, 0.0, false, label, p_color);
}

// -----------------------------------------------------------------------------
//! Table of every joint: mode, position, velocity and plot toggle.
static void jointsTable(App& p_app)
{
    robotik::Robot& robot = shownRobot(p_app);
    robotik::JointSet& joints = robot.getJoints();

    // Another robot: its first joint is plotted until the person chooses.
    if (p_app.ui.plotted.size() != joints.countJoints())
    {
        p_app.ui.plotted.assign(joints.countJoints(), false);
        if (!p_app.ui.plotted.empty())
            p_app.ui.plotted.front() = true;
    }
    std::size_t const latest = p_app.history.latest();
    ImGuiTableFlags const flags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
        ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY |
        ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Hideable;
    // A new robot has other joint names: give the table a new id so the
    // name column is sized again.
    ImGui::PushID(robot.getName().c_str());
    bool const details_changed =
        ImGui::Checkbox("Show details", &p_app.ui.joint_details);
    ImGui::SetItemTooltip(
        "Show joint limits, velocity, acceleration, effort and jog controls.");
    if (!beginTable("joints/compact", 9, flags))
    {
        ImGui::PopID();
        return;
    }

    // The names are never cut: the column takes the width of the longest.
    float name_width = ImGui::CalcTextSize("Joint").x;
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        name_width = std::max(
            name_width, ImGui::CalcTextSize(joints.getName(id).c_str()).x);
    }

    // The last six columns are hidden until "Show details".
    ImGui::TableSetupScrollFreeze(2, 1);
    ImGui::TableSetupColumn("Plot", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn(
        "Joint", ImGuiTableColumnFlags_WidthFixed, name_width);
    ImGui::TableSetupColumn(
        "Position", ImGuiTableColumnFlags_WidthStretch, 2.2F);
    ImGui::TableSetupColumn("Min",
                            ImGuiTableColumnFlags_WidthFixed |
                                ImGuiTableColumnFlags_DefaultHide);
    ImGui::TableSetupColumn("Max",
                            ImGuiTableColumnFlags_WidthFixed |
                                ImGuiTableColumnFlags_DefaultHide);
    ImGui::TableSetupColumn("Velocity / limit",
                            ImGuiTableColumnFlags_WidthStretch |
                                ImGuiTableColumnFlags_DefaultHide,
                            1.4F);
    ImGui::TableSetupColumn("Accel.",
                            ImGuiTableColumnFlags_WidthFixed |
                                ImGuiTableColumnFlags_DefaultHide);
    ImGui::TableSetupColumn("Effort / limit",
                            ImGuiTableColumnFlags_WidthStretch |
                                ImGuiTableColumnFlags_DefaultHide,
                            1.4F);
    ImGui::TableSetupColumn("Jog",
                            ImGuiTableColumnFlags_WidthFixed |
                                ImGuiTableColumnFlags_DefaultHide);
    if (details_changed)
        for (int column = 3; column < 9; ++column)
            ImGui::TableSetColumnEnabled(column, p_app.ui.joint_details);
    ImGui::TableHeadersRow();

    // One row per joint; its cells follow the order of the columns.
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        JointInfo const info = infoOf(joints, id);
        ImGui::PushID(static_cast<int>(id));
        ImGui::TableNextRow();

        ImGui::TableNextColumn();
        bool plotted = p_app.ui.plotted[id];
        if (ImGui::Checkbox("##plot", &plotted))
        {
            p_app.ui.plotted[id] = plotted;
        }

        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        if (joints.hasFault(id))
        {
            ImGui::TextColored(RED, "%s", joints.getName(id).c_str());
            ImGui::SetItemTooltip("Motor in fault: %s", joints.getFault(id));
        }
        else
        {
            ImGui::TextUnformatted(joints.getName(id).c_str());
        }

        ImGui::TableNextColumn();
        positionCell(p_app, id, info);

        limitCell(info, info.lower);
        limitCell(info, info.upper);

        // Orange just below the largest speed: the joint cannot go faster.
        double const velocity = joints.getVelocity(id);
        bool const fast = std::isfinite(info.velocity) &&
                          std::abs(velocity) >= 0.98 * info.velocity;
        measureCell(velocity,
                    info.velocity,
                    info.unit,
                    info.velocity_unit,
                    fast ? ORANGE : GREEN);

        // No sample yet in the history: no acceleration to show.
        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        double const accel =
            latest < JointHistory::CAPACITY &&
                    id < p_app.history.acceleration.size()
                ? static_cast<double>(p_app.history.acceleration[id][latest])
                : 0.0;
        ImGui::Text("%.0f", accel * info.unit);
        ImGui::SetItemTooltip("Acceleration, %s, from two velocity "
                              "samples.\nNo limit is declared in the URDF.",
                              info.accel_unit);

        // Red at the largest effort: the motor may no longer hold its load.
        double const effort = joints.getEffort(id);
        bool const saturated =
            std::isfinite(info.effort) && std::abs(effort) >= info.effort;
        measureCell(effort,
                    info.effort,
                    1.0,
                    info.effort_unit,
                    saturated ? RED : GREEN);
        if (saturated)
        {
            ImGui::SetItemTooltip("Saturated: the motor gives all it can.");
        }

        ImGui::TableNextColumn();

        // Jog: small moves by hand. Not when a plugin advances the time.
        ImGui::BeginDisabled(p_app.owns_clock);
        double const step = info.linear
                                ? static_cast<double>(p_app.teach.linear_step)
                                : static_cast<double>(p_app.teach.joint_step);
        if (ImGui::SmallButton(" - "))
        {
            takeArm(p_app);
            jogJoint(p_app.teach.pendant, robot, id, -step);
        }
        ImGui::SameLine(0.0F, 2.0F);
        if (ImGui::SmallButton(" + "))
        {
            takeArm(p_app);
            jogJoint(p_app.teach.pendant, robot, id, step);
        }
        ImGui::EndDisabled();
        ImGui::PopID();
    }
    endTable();
    ImGui::PopID();
}

// --- Plots ------------------------------------------------------------------

//! One curve of the joint plot: samples and the scale of the display.
struct Series
{
    JointHistory const* history;
    std::vector<float> const* values;
    double scale;
    //! When set, the curve is values minus this (an error).
    std::vector<float> const* minus;
};

// -----------------------------------------------------------------------------
//! One sample of a joint plot, in display units.
static ImPlotPoint sample(int p_index, void* p_data)
{
    auto const* series = static_cast<Series const*>(p_data);
    std::size_t const slot =
        (series->history->head + static_cast<std::size_t>(p_index)) %
        JointHistory::CAPACITY;
    double value = static_cast<double>((*series->values)[slot]);
    if (series->minus != nullptr)
    {
        value -= static_cast<double>((*series->minus)[slot]);
    }
    return ImPlotPoint(static_cast<double>(series->history->time[slot]),
                       value * series->scale);
}

// -----------------------------------------------------------------------------
void robotPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Joints, "Joints"))
    {
        ImGui::End();
        return;
    }
    if (!p_app.simulation)
    {
        emptyState("No scenario loaded.");
        ImGui::End();
        return;
    }
    header(p_app);
    ImGui::Spacing();
    jointsTable(p_app);
    ImGui::End();
}

// -----------------------------------------------------------------------------
void plotsPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Plots, "Joint plots"))
    {
        ImGui::End();
        return;
    }
    plotsView(p_app);
    ImGui::End();
}

// -----------------------------------------------------------------------------
void plotsView(App& p_app)
{
    if (!p_app.simulation || p_app.history.count == 0U)
    {
        emptyState("No data yet: press Play.");
        return;
    }
    robotik::JointSet const& joints =
        shownRobot(p_app).getJoints();
    JointHistory const& history = p_app.history;
    if (p_app.ui.plotted.size() != joints.countJoints())
    {
        p_app.ui.plotted.assign(joints.countJoints(), false);
        if (!p_app.ui.plotted.empty())
            p_app.ui.plotted.front() = true;
    }
    // One short line: what to plot, which joints, how long.
    ImGui::SetNextItemWidth(130.0F);
    ImGui::Combo("##measurement",
                 &p_app.ui.plot_quantity,
                 "Position\0Velocity\0Acceleration\0Jerk\0Effort\0"
                 "Position error\0Velocity error\0All six\0");
    ImGui::SetItemTooltip("Quantity. An error is the reference of the joint "
                          "loop minus the measure.");
    std::size_t selected = 0;
    robotik::JointId only = 0;
    for (robotik::JointId id = 0;
         id < joints.countJoints() && id < p_app.ui.plotted.size();
         ++id)
    {
        if (p_app.ui.plotted[id])
        {
            ++selected;
            only = id;
        }
    }
    std::string const preview = selected == 1U
                                    ? joints.getName(only)
                                    : std::to_string(selected) + " joints";
    ImGui::SameLine();
    ImGui::SetNextItemWidth(120.0F);
    if (ImGui::BeginCombo("##joints", preview.c_str()))
    {
        // A check box per joint: the ones plotted are seen at a glance, and
        // the list stays open to pick several.
        for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
        {
            bool plotted = p_app.ui.plotted[id];
            if (ImGui::Checkbox(joints.getName(id).c_str(), &plotted))
                p_app.ui.plotted[id] = plotted;
        }
        ImGui::EndCombo();
    }
    ImGui::SetItemTooltip("Joints plotted. With one joint, red lines show "
                          "its limits.");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(90.0F);
    ImGui::SliderFloat(
        "##window", &p_app.ui.plot_window_s, 2.0F, 30.0F, "last %.0f s");
    ImGui::SameLine();
    ImGui::Checkbox("Reference", &p_app.ui.plot_reference);
    ImGui::SetItemTooltip("Faded line: what the joint loop was asked (position, "
                          "velocity and acceleration plots).");
    ImGui::SameLine();
    if (ImGui::Button("Save CSV"))
    {
        std::filesystem::path const path =
            std::filesystem::absolute("joints_" + p_app.ui.robot + ".csv");
        std::string const error = history.saveCsv(joints, path);
        p_app.ui.plot_saved = error.empty() ? "saved " + path.string() : error;
    }
    ImGui::SetItemTooltip("Write every sample kept (%zu), in SI units, to "
                          "joints_<robot>.csv in the current folder.",
                          JointHistory::CAPACITY);
    if (!p_app.ui.plot_saved.empty())
    {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", p_app.ui.plot_saved.c_str());
    }
    if (selected == 0U)
    {
        emptyState("Choose joints to plot.");
        return;
    }

    double const now = static_cast<double>(history.time[history.latest()]);
    double const from =
        std::max(0.0, now - static_cast<double>(p_app.ui.plot_window_s));
    // Rows of the quantity combo; ALL shows the first six.
    enum Row
    {
        POSITION,
        VELOCITY,
        ACCELERATION,
        JERK,
        EFFORT,
        POSITION_ERROR,
        VELOCITY_ERROR,
        ALL
    };
    static constexpr char const* TITLES[] = {
        "Position", "Velocity",       "Acceleration",  "Jerk",
        "Effort",   "Position error", "Velocity error"
    };
    std::vector<std::vector<float>> const* const SERIES[] = {
        &history.position, &history.velocity, &history.acceleration,
        &history.jerk,     &history.effort,   nullptr,
        nullptr
    };
    std::vector<std::vector<float>> const* const REFERENCES[] = {
        &history.reference_position,
        &history.reference_velocity,
        &history.reference_acceleration,
        nullptr,
        nullptr,
        &history.reference_position,
        &history.reference_velocity
    };
    // An error plot subtracts the measure from the reference.
    std::vector<std::vector<float>> const* const MEASURES[] = {
        nullptr, nullptr, nullptr, nullptr, nullptr,
        &history.position, &history.velocity
    };
    ImPlotSubplotFlags const flags =
        ImPlotSubplotFlags_LinkAllX | ImPlotSubplotFlags_ShareItems;
    ImVec2 const area = ImGui::GetContentRegionAvail();
    // Two by two when there is room for it, one column otherwise.
    bool const all = p_app.ui.plot_quantity == ALL;
    int const columns = area.x > 1.6F * area.y ? 3 : 2;
    int const count = all ? 6 : 1;
    int const plot_columns = all ? columns : 1;
    if (ImPlot::BeginSubplots(
            "##joints", count / plot_columns, plot_columns, area, flags))
    {
        for (int plot = 0; plot < count; ++plot)
        {
            int const row = all ? plot : p_app.ui.plot_quantity;
            // One plot is named by the selector above: no title.
            if (!ImPlot::BeginPlot(TITLES[row],
                                   ImVec2(-1.0F, 0.0F),
                                   ImPlotFlags_NoMenus |
                                       (all ? 0 : ImPlotFlags_NoTitle)))
            {
                continue;
            }
            ImPlot::SetupAxes(nullptr, nullptr, 0, ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxisLimits(ImAxis_X1,
                                    from,
                                    std::max(now, 0.1),
                                    p_app.playing ? ImPlotCond_Always
                                                  : ImPlotCond_Once);
            for (robotik::JointId id = 0;
                 id < joints.countJoints() && id < p_app.ui.plotted.size();
                 ++id)
            {
                if (!p_app.ui.plotted[id] || id >= history.position.size())
                {
                    continue;
                }
                JointInfo const info = infoOf(joints, id);
                // Efforts stay in N or N·m; motions use degrees for angles.
                double const scale = row == EFFORT ? 1.0 : info.unit;
                std::string const& name = joints.getName(id);
                if (MEASURES[row] != nullptr)
                {
                    Series series{ &history,
                                   &(*REFERENCES[row])[id],
                                   scale,
                                   &(*MEASURES[row])[id] };
                    ImPlot::PlotLineG(name.c_str(),
                                      &sample,
                                      &series,
                                      static_cast<int>(history.count));
                    continue;
                }
                Series series{ &history, &(*SERIES[row])[id], scale, nullptr };
                ImPlot::PlotLineG(name.c_str(),
                                  &sample,
                                  &series,
                                  static_cast<int>(history.count));
                if (p_app.ui.plot_reference && REFERENCES[row] != nullptr)
                {
                    // Same color as the measure, faded (ImPlot draws no
                    // dashes), one legend entry.
                    Series reference{
                        &history, &(*REFERENCES[row])[id], scale, nullptr
                    };
                    ImPlotSpec spec;
                    spec.LineColor = ImPlot::GetLastItemColor();
                    spec.LineColor.w = 0.45F;
                    spec.Flags = static_cast<int>(ImPlotItemFlags_NoLegend);
                    spec.LineWeight = 2.5F;
                    ImPlot::PlotLineG((name + "##reference").c_str(),
                                      &sample,
                                      &reference,
                                      static_cast<int>(history.count),
                                      spec);
                }
                if (selected == 1U)
                {
                    double limits[2] = { 0.0, 0.0 };
                    int count = 0;
                    if (row == POSITION && info.bounded)
                    {
                        limits[0] = info.lower * info.unit;
                        limits[1] = info.upper * info.unit;
                        count = 2;
                    }
                    else if (row == VELOCITY && std::isfinite(info.velocity))
                    {
                        limits[0] = -info.velocity * info.unit;
                        limits[1] = info.velocity * info.unit;
                        count = 2;
                    }
                    else if (row == EFFORT && std::isfinite(info.effort))
                    {
                        limits[0] = -info.effort;
                        limits[1] = info.effort;
                        count = 2;
                    }
                    if (count > 0)
                    {
                        ImPlotSpec spec;
                        spec.LineColor = ImVec4(0.95F, 0.35F, 0.35F, 0.6F);
                        spec.Flags =
                            static_cast<int>(ImPlotInfLinesFlags_Horizontal) |
                            static_cast<int>(ImPlotItemFlags_NoLegend);
                        ImPlot::PlotInfLines("##limits", limits, count, spec);
                    }
                }
            }
            ImPlot::EndPlot();
        }
        ImPlot::EndSubplots();
    }
}
