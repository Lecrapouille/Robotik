// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "UI/Ui.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Trajectory.hpp"
#include "RobotIK/Simulation/Scenario/Trajectory.hpp"
#include "RobotIK/Simulation/Scene/Components/Robots.hpp"

#include "Compages/Renderer/Scene/Scene.hpp"

#include "imgui_stdlib.h"
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <span>
#include <string>
#include <utility>
#include <vector>

// -----------------------------------------------------------------------------
void takeArm(App& p_app)
{
    if (p_app.simulation && p_app.teach.player.isPlaying())
    {
        // A jog or a new replay stops the one that runs.
        p_app.teach.player.stop(shownRobot(p_app));
    }
    if (p_app.teach.manual || p_app.owns_clock || !p_app.simulation)
    {
        return;
    }
    p_app.teach.manual = true;
    p_app.simulation->mission().suspend(true);
    shownRobot(p_app).joints().hold();
}

// -----------------------------------------------------------------------------
void syncTeachAxes(App& p_app, bool p_visible)
{
    if (!p_app.simulation || !p_app.scene || !p_app.world || !p_app.scene_view)
    {
        return;
    }
    TeachWatch& teach = p_app.teach;
    robotik::Robot& robot = shownRobot(p_app);
    std::string const& frame = teach.pendant.frame(robot);
    bool const show =
        p_visible && teach.show_axes && !frame.empty() && !p_app.owns_clock;
    if (!teach.axes_made || !p_app.world->alive(teach.axes[0].id()))
    {
        if (!show)
        {
            return;
        }
        // Red X, green Y, blue Z, as in 3D modelling tools.
        constexpr float COLORS[3][3] = { { 0.95F, 0.20F, 0.20F },
                                         { 0.25F, 0.85F, 0.30F },
                                         { 0.25F, 0.45F, 1.00F } };
        constexpr char const* NAMES[3] = { "teach_axis_x",
                                           "teach_axis_y",
                                           "teach_axis_z" };
        for (std::size_t i = 0; i < 3U; ++i)
        {
            teach.axes[i] =
                p_app.scene->box(NAMES[i],
                                 compages::renderer::color(
                                     COLORS[i][0], COLORS[i][1], COLORS[i][2]));
            teach.axes[i].parent(shownScene(p_app).root());
            p_app.scene_view->overlay(teach.axes[i]);
        }
        teach.axes_made = true;
    }
    if (!show)
    {
        for (compages::world::Entity& axis : teach.axes)
        {
            axis.enable(false);
        }
        return;
    }
    // Each arrow is a thin box from the frame origin along its axis. Poses
    // are in the robot base frame, like the waypoint markers.
    constexpr double LENGTH = 0.10;
    constexpr float THICKNESS = 0.004F;
    robotik::Pose const pose = robot.requireFramePose(frame);
    compages::Quatf const rotation(static_cast<float>(pose.rotation.w),
                                   static_cast<float>(pose.rotation.x),
                                   static_cast<float>(pose.rotation.y),
                                   static_cast<float>(pose.rotation.z));
    for (std::size_t i = 0; i < 3U; ++i)
    {
        robotik::Vector3 half = robotik::Vector3::ZERO;
        half[static_cast<int>(i)] = 0.5 * LENGTH;
        robotik::Vector3 const center = pose * half;
        float const length = static_cast<float>(LENGTH);
        teach.axes[i]
            .enable(true)
            .position(static_cast<float>(center.x),
                      static_cast<float>(center.y),
                      static_cast<float>(center.z))
            .rotation(rotation)
            .scale(i == 0U ? length : THICKNESS,
                   i == 1U ? length : THICKNESS,
                   i == 2U ? length : THICKNESS);
    }
}

// -----------------------------------------------------------------------------
//! Moves the waypoint markers so they follow the recorded poses.
static void syncMarkers(App& p_app)
{
    if (!p_app.simulation || !p_app.scene || !p_app.world || !p_app.scene_view)
    {
        return;
    }
    // Where the moved frame is at each waypoint (forward kinematics).
    robotik::Robot const& robot = shownRobot(p_app);
    robotik::Result<robotik::CartesianTrajectory> poses =
        robotik::toCartesian(robot,
                             p_app.teach.pendant.trajectory(),
                             p_app.teach.pendant.frame(robot));
    std::vector<robotik::CartesianWaypoint> const points =
        poses ? poses.take().waypoints
              : std::vector<robotik::CartesianWaypoint>{};
    std::vector<compages::world::Entity>& markers = p_app.teach.markers;
    compages::world::Entity const root = shownScene(p_app).root();
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        if (i == markers.size() || !p_app.world->alive(markers[i].id()))
        {
            compages::world::Entity marker = p_app.scene->box(
                "teach_" + std::to_string(++p_app.teach.marker_serial),
                compages::renderer::color(1.0F, 0.72F, 0.15F));
            marker.parent(root).scale(0.02F);
            p_app.scene_view->overlay(marker);
            if (i == markers.size())
            {
                markers.push_back(marker);
            }
            else
            {
                markers[i] = marker;
            }
        }
        robotik::Vector3 const at = points[i].pose.position;
        markers[i]
            .position(static_cast<float>(at.x),
                      static_cast<float>(at.y),
                      static_cast<float>(at.z))
            .set(robotik::ecs::TeachMarker{ i });
    }
    while (markers.size() > points.size())
    {
        if (p_app.world->alive(markers.back().id()))
        {
            markers.back().destroy();
        }
        markers.pop_back();
    }
}

// -----------------------------------------------------------------------------
//! Select the mounted tool. Changing it reloads the scenario with the selected
//! model.
//! @return True when the simulation was reloaded. The caller must stop using
//! the previous robot.
static bool changeTool(App& p_app)
{
    robotik::CellDesc const& world = p_app.simulation->scenario().cell;
    robotik::EntityDesc const* mounted =
        robotik::mountedTool(world, p_app.ui.robot);
    std::string const current =
        mounted != nullptr ? mounted->id : std::string{};
    std::string const label = current.empty() ? std::string("None") : current;

    bool changed = false;
    std::string chosen;
    ImGui::SetNextItemWidth(-1.0F);
    if (!ImGui::BeginCombo("##tool", label.c_str()))
    {
        return false;
    }
    if (ImGui::Selectable("None", current.empty()))
    {
        changed = !current.empty();
    }
    for (robotik::EntityDesc const& tool : world.entities)
    {
        if (tool.type != robotik::EntityDesc::Type::Tool)
        {
            continue;
        }
        bool const selected = tool.id == current;
        if (ImGui::Selectable(tool.id.c_str(), selected) && !selected)
        {
            changed = true;
            chosen = tool.id;
        }
        if (ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("%s", tool.model_ref.c_str());
        }
    }
    ImGui::EndCombo();
    if (!changed)
    {
        return false;
    }
    p_app.tool_override = true;
    p_app.tool_override_name = std::move(chosen);
    p_app.tool_override_robot = p_app.ui.robot;
    p_app.load(true);
    return true;
}

// -----------------------------------------------------------------------------
//! A suction cup: on, it holds what it touches.
static void triggerVacuum(App& p_app, robotik::Robot& p_robot)
{
    robotik::VacuumGripper* gripper =
        p_robot.actuators().findFirst<robotik::VacuumGripper>();
    if (gripper == nullptr)
    {
        ImGui::TextDisabled("Trigger: no suction cup");
        return;
    }
    bool on = gripper->isSuctionOn();
    if (ImGui::Checkbox("Trigger", &on))
    {
        takeArm(p_app);
        gripper->setSuction(on);
    }
}

// -----------------------------------------------------------------------------
//! A gripper with fingers: its sliding joints go to one end of their range.
static void triggerFingers(App& p_app, robotik::Robot& p_robot)
{
    robotik::JointSet& joints = p_robot.joints();

    // Closed when every finger is asked to be in the lower half of its range.
    bool closed = true;
    bool any = false;
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        if (!joints.isPrismatic(id))
        {
            continue;
        }
        any = true;
        auto const limits = joints.limits(joints.requirePrismatic(id));
        double const mid = 0.5 * (limits.lower.value() + limits.upper.value());
        double const commanded = robotik::isPositionMode(joints.mode(id))
                                     ? joints.target(id)
                                     : joints.position(id);
        closed = closed && commanded <= mid;
    }

    // A gripper without a finger joint: the box is shown, but greyed.
    if (!any)
    {
        ImGui::BeginDisabled();
    }
    if (ImGui::Checkbox("Trigger", &closed))
    {
        takeArm(p_app);

        // All the fingers go to the same end.
        for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
        {
            if (!joints.isPrismatic(id))
            {
                continue;
            }
            auto const limits = joints.limits(joints.requirePrismatic(id));
            joints.moveTo(id,
                          closed ? limits.lower.value() : limits.upper.value());
        }
    }
    if (!any)
    {
        ImGui::EndDisabled();
    }
    ImGui::SameLine();
    ImGui::TextDisabled(any ? (closed ? "closed" : "open")
                            : "the gripper has no finger joint");
}

// -----------------------------------------------------------------------------
//! A drill: its spindle turns at a constant speed.
static void triggerDrill(App& p_app, robotik::Robot& p_robot)
{
    robotik::JointSet& joints = p_robot.joints();
    robotik::JointId const spindle = joints.find("drill_spindle_joint");
    if (spindle == robotik::NO_JOINT)
    {
        ImGui::TextDisabled("Trigger: no spindle");
        return;
    }

    // It turns when it follows a speed that is not zero.
    bool spinning = joints.mode(spindle) == robotik::JointMode::Velocity &&
                    std::abs(joints.target(spindle)) > 1e-3;
    if (ImGui::Checkbox("Trigger", &spinning))
    {
        takeArm(p_app);
        if (!spinning)
        {
            joints.hold(spindle);
        }
        else
        {
            // The speed of the URDF, 20 rad/s at most: enough to see it turn.
            double speed =
                joints.limits(joints.requireRevolute(spindle)).velocity.value();
            if (!(speed > 0.0))
            {
                speed = 20.0;
            }
            joints.spin(spindle, std::min(speed, 20.0));
        }
    }
    ImGui::SameLine();
    ImGui::TextDisabled(spinning ? "spinning" : "stopped");
}

// -----------------------------------------------------------------------------
//! Actuates the mounted tool: suction, finger close, or spindle.
static void triggerTool(App& p_app, robotik::Robot& p_robot)
{
    // Kind of tool: the model key of its asset id (robotik.tools.vacuum).
    robotik::EntityDesc const* tool =
        robotik::mountedTool(p_app.simulation->scenario().cell, p_robot.id());
    std::string mounted;
    if (tool != nullptr)
    {
        mounted =
            tool->model_ref.substr(tool->model_ref.find_last_of('.') + 1U);
    }
    if (mounted == "vacuum")
    {
        triggerVacuum(p_app, p_robot);
    }
    else if (mounted == "gripper")
    {
        triggerFingers(p_app, p_robot);
    }
    else if (mounted == "drill")
    {
        triggerDrill(p_app, p_robot);
    }
    else
    {
        ImGui::TextDisabled("Trigger: this tool has none");
    }
}

// -----------------------------------------------------------------------------
//! One jog row: "-" value "+" for a translation or a rotation axis.
//! Greyed when the joints above the frame cannot move along @p_axis.
static void jogRow(App& p_app,
                   char const* p_axis,
                   robotik::Vector3m const& p_shift,
                   robotik::Vector3rad const& p_turn,
                   bool p_movable)
{
    robotik::Robot& robot = shownRobot(p_app);
    ImGui::PushID(p_axis);
    ImGui::BeginDisabled(!p_movable);
    char const* const why = "The joints above this frame cannot move it "
                            "along this axis now.";
    ImGui::TableNextColumn();
    if (ImGui::Button("-", ImVec2(-1.0F, 0.0F)))
    {
        takeArm(p_app);
        p_app.teach.pendant.jogTool(robot, -p_shift, -p_turn);
    }
    if (!p_movable)
    {
        ImGui::SetItemTooltip("%s", why);
    }
    ImGui::TableNextColumn();
    ImGui::AlignTextToFramePadding();
    float const width = ImGui::CalcTextSize(p_axis).x;
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() +
                         (ImGui::GetContentRegionAvail().x - width) * 0.5F);
    ImGui::TextUnformatted(p_axis);
    ImGui::TableNextColumn();
    if (ImGui::Button("+", ImVec2(-1.0F, 0.0F)))
    {
        takeArm(p_app);
        p_app.teach.pendant.jogTool(robot, p_shift, p_turn);
    }
    if (!p_movable)
    {
        ImGui::SetItemTooltip("%s", why);
    }
    ImGui::EndDisabled();
    ImGui::PopID();
}

// -----------------------------------------------------------------------------
//! The frame to move: the work frame of the robot (its tool), or any
//! other link: a foot of a humanoid, a leg tip of a hexapod...
static void frameChoice(App& p_app)
{
    robotik::Robot& robot = shownRobot(p_app);
    robotik::TeachPendant& pendant = p_app.teach.pendant;
    std::string const& current = pendant.frame(robot);
    std::string const work = robot.tool().empty() ? std::string("(none)")
                                                  : robot.tool() + "  (tool)";
    if (!ImGui::BeginCombo("##frame",
                           current == robot.tool() ? work.c_str()
                                                   : current.c_str()))
    {
        return;
    }
    if (ImGui::Selectable(work.c_str(), current == robot.tool()))
    {
        pendant.setFrame({});
    }
    ImGui::Separator();
    for (std::string const& link : robot.kinematics().linkFrames())
    {
        // The base and the links fixed to it: no joint moves them.
        if (link == robot.tool() ||
            robot.kinematics().requireChainDofs(link) == 0U)
        {
            continue;
        }
        if (ImGui::Selectable(link.c_str(), link == current))
        {
            pendant.setFrame(link);
        }
    }
    ImGui::EndCombo();
}

// -----------------------------------------------------------------------------
//! Jog buttons that move a frame by one step in the base frame.
static void cartesianJog(App& p_app)
{
    robotik::Robot& robot = shownRobot(p_app);
    ImGui::SeparatorText("Move a frame");
    ImGui::SameLine();
    helpMarker("Each press moves the chosen frame by one step in the robot "
               "base frame: the "
               "tool (TCP), or any link of the robot. Inverse kinematics "
               "(Pinocchio) finds "
               "the joint angles. Moving takes the robot from the mission "
               "(Manual mode).");
    float const axes_width = ImGui::CalcTextSize("Axes").x +
                             ImGui::GetFrameHeight() +
                             ImGui::GetStyle().ItemInnerSpacing.x;
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - axes_width -
                            ImGui::GetStyle().ItemSpacing.x);
    frameChoice(p_app);
    ImGui::SameLine();
    ImGui::Checkbox("Axes", &p_app.teach.show_axes);
    ImGui::SetItemTooltip(
        "Show the frame in the 3D view: X red, Y green, Z blue.");
    std::string const& frame = p_app.teach.pendant.frame(robot);
    if (!frame.empty())
    {
        robotik::Pose const pose = robot.requireFramePose(frame);
        ImGui::TextDisabled("%s at  x %.3f  y %.3f  z %.3f m",
                            frame.c_str(),
                            pose.position.x,
                            pose.position.y,
                            pose.position.z);
        std::size_t const dofs = robot.kinematics().requireChainDofs(frame);
        if (dofs < 6U)
        {
            ImGui::TextDisabled("%zu joint%s above it: a move places its "
                                "position or its orientation, not both.",
                                dofs,
                                dofs == 1U ? "" : "s");
        }
    }
    std::array<bool, 6> const axes = p_app.teach.pendant.jogAxes(robot);
    robotik::Length const linear(p_app.teach.linear_step);
    robotik::Length const still(0.0);
    robotik::Radians const angular(p_app.teach.angular_step);
    robotik::Radians const straight(0.0);
    robotik::Vector3m const no_shift = robotik::Vector3m::ZERO;
    robotik::Vector3rad const no_turn = robotik::Vector3rad::ZERO;
    if (beginTable("jog", 7, ImGuiTableFlags_SizingStretchSame))
    {
        // Two blocks of three columns: translation, then rotation.
        for (int column = 0; column < 7; ++column)
        {
            ImGui::TableSetupColumn(column == 3 ? "##gap" : nullptr,
                                    column == 3
                                        ? ImGuiTableColumnFlags_WidthFixed
                                        : ImGuiTableColumnFlags_WidthStretch,
                                    column == 3 ? 12.0F : 0.0F);
        }
        jogRow(p_app, "X", { linear, still, still }, no_turn, axes[0]);
        ImGui::TableNextColumn();
        jogRow(p_app, "Rx", no_shift, { angular, straight, straight }, axes[3]);
        jogRow(p_app, "Y", { still, linear, still }, no_turn, axes[1]);
        ImGui::TableNextColumn();
        jogRow(p_app, "Ry", no_shift, { straight, angular, straight }, axes[4]);
        jogRow(p_app, "Z", { still, still, linear }, no_turn, axes[2]);
        ImGui::TableNextColumn();
        jogRow(p_app, "Rz", no_shift, { straight, straight, angular }, axes[5]);
        endTable();
    }
    float const half =
        (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) *
        0.5F;
    ImGui::SetNextItemWidth(half);
    ImGui::SliderFloat(
        "##linear", &p_app.teach.linear_step, 0.001F, 0.05F, "step %.3f m");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(half);
    ImGui::SliderFloat(
        "##angular", &p_app.teach.angular_step, 0.01F, 0.30F, "step %.2f rad");
    ImGui::SetNextItemWidth(half);
    ImGui::SliderFloat("##joint",
                       &p_app.teach.joint_step,
                       0.01F,
                       0.40F,
                       "joint step %.2f rad");
    ImGui::SetItemTooltip("Step of the - and + buttons of the Joints panel.");
}

// -----------------------------------------------------------------------------
//! What the panel writes after a command: why it was refused, or nothing.
static std::string reasonOf(robotik::Result<void> const& p_done)
{
    return p_done ? std::string() : p_done.error();
}

// -----------------------------------------------------------------------------
//! Record, edit and play the pendant waypoints.
static void waypoints(App& p_app)
{
    robotik::Robot& robot = shownRobot(p_app);
    robotik::TeachPendant& pendant = p_app.teach.pendant;
    ImGui::SeparatorText("Waypoints");
    ImGui::SameLine();
    helpMarker(
        "Record the current pose as a waypoint, then play them in order. "
        "The duration is the time to reach the waypoint from the previous "
        "one.");

    // Record: a label, a duration, and the pose of the arm now.
    float const width = ImGui::GetContentRegionAvail().x;
    ImGui::SetNextItemWidth(width * 0.45F);
    ImGui::InputTextWithHint("##label", "label (optional)", &p_app.teach.label);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(width * 0.30F);
    ImGui::SliderFloat(
        "##duration", &p_app.teach.duration, 0.2F, 8.0F, "%.1f s");
    ImGui::SameLine();
    if (ImGui::Button("Record", ImVec2(-1.0F, 0.0F)))
    {
        pendant.record(
            robot, p_app.teach.label, robotik::Seconds(p_app.teach.duration));
    }

    // The recorded waypoints; the one that the arm goes to is coloured.
    robotik::TrajectoryPlayer& player = p_app.teach.player;
    std::vector<robotik::JointWaypoint> const& points =
        pendant.trajectory().waypoints;
    if (points.empty())
    {
        ImGui::TextDisabled("No waypoint yet.");
    }
    else if (beginTable("waypoints",
                        4,
                        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV))
    {
        ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Label", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Duration", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableHeadersRow();
        int erase = -1;
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            ImGui::PushID(static_cast<int>(i));
            ImGui::TableNextRow();
            if (player.targetIndex() == static_cast<int>(i))
            {
                ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1,
                                       IM_COL32(255, 184, 38, 50));
            }
            ImGui::TableNextColumn();
            ImGui::Text("%zu", i);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(
                points[i].label.empty() ? "-" : points[i].label.c_str());
            ImGui::TableNextColumn();
            if (points[i].duration)
            {
                ImGui::Text("%.1f s", points[i].duration->value());
            }
            else
            {
                ImGui::TextDisabled("auto");
            }
            ImGui::TableNextColumn();
            if (ImGui::SmallButton("Go"))
            {
                takeArm(p_app);
                p_app.teach.refusal =
                    reasonOf(player.goTo(robot, pendant.trajectory(), i));
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Delete"))
            {
                erase = static_cast<int>(i);
            }
            ImGui::PopID();
        }
        endTable();

        // Only after the loop: erasing inside it would change the list it
        // reads.
        if (erase >= 0)
        {
            pendant.erase(static_cast<std::size_t>(erase));
        }
    }

    // Play them in order, once or again and again.
    ImGui::BeginDisabled(points.empty());
    if (ImGui::Button(player.isPlaying() ? "Playing..." : "Play waypoints"))
    {
        takeArm(p_app);
        p_app.teach.refusal = reasonOf(
            player.play(robot, pendant.trajectory(), p_app.teach.loop));
    }
    ImGui::SameLine();
    ImGui::Checkbox("Loop", &p_app.teach.loop);
    ImGui::SameLine();
    if (ImGui::Button("Stop"))
    {
        player.stop(robot);
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear all"))
    {
        player.stop(robot);
        pendant.clear();
    }
    // Keep the taught waypoints in a file that a scenario can name.
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.7F);
    ImGui::InputText("##save_path", &p_app.teach.save_path);
    ImGui::SameLine();
    if (ImGui::Button("Save", ImVec2(-1.0F, 0.0F)))
    {
        robotik::Result<void> const saved = robotik::saveTrajectory(
            p_app.teach.save_path, robotik::Trajectory(pendant.trajectory()));
        p_app.teach.save_status =
            saved
                ? "Saved in " +
                      std::filesystem::absolute(p_app.teach.save_path).string()
                : saved.error();
    }
    ImGui::SetItemTooltip("Write the waypoints in a x.trajectory.yaml file. "
                          "Name it under trajectories: in a scenario.");
    ImGui::EndDisabled();

    // What the last save did, and why a move was refused.
    if (!p_app.teach.save_status.empty())
    {
        ImGui::TextWrapped("%s", p_app.teach.save_status.c_str());
    }
    for (std::string const* error : { &pendant.error(), &p_app.teach.refusal })
    {
        if (!error->empty())
        {
            ImGui::TextColored(RED, "%s", error->c_str());
        }
    }
}

// -----------------------------------------------------------------------------
void teachPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Teach, "Teach Pendant"))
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
    if (p_app.owns_clock)
    {
        emptyState("Manual moves are not available while the RL plugin drives "
                   "the robot.");
        ImGui::End();
        return;
    }

    // A humanoid or a fly has no tool to mount: no Tool section.
    robotik::CellDesc const& world = p_app.simulation->scenario().cell;
    bool const tools = std::ranges::any_of(
        world.entities,
        [](robotik::EntityDesc const& p_entity) noexcept
        { return p_entity.type == robotik::EntityDesc::Type::Tool; });
    if (tools)
    {
        ImGui::SeparatorText("Tool");
        if (changeTool(p_app))
        {
            ImGui::End();
            return;
        }
        triggerTool(p_app, shownRobot(p_app));
    }

    cartesianJog(p_app);
    waypoints(p_app);
    syncMarkers(p_app);
    ImGui::End();
}
