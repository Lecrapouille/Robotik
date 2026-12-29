// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
#include "UI/Ui.hpp"

#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <imgui.h>

#include <string>
#include <unordered_set>

// -----------------------------------------------------------------------------
//! Says whether beliefs are filled from the ground truth.
static void perceptionLine(robotik::Simulation const& p_simulation)
{
    if (robotik::hasPerceptionMock(p_simulation.mission()))
    {
        badge("MOCK", ORANGE);
        ImGui::SameLine();
        ImGui::TextDisabled(
            "the ground truth feeds the beliefs (no camera image)");
    }
    else
    {
        badge("SENSORS", GREEN);
        ImGui::SameLine();
        ImGui::TextDisabled("beliefs come from perception only");
    }
}

// -----------------------------------------------------------------------------
void beliefsPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Beliefs, "World model"))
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
    robotik::Simulation& simulation = *p_app.simulation;
    perceptionLine(simulation);
    ImGui::SameLine();
    helpMarker(
        "Truth is the state of the simulated world. Belief is what the robot "
        "thinks, "
        "built by perception. Skills only see beliefs. The error is the "
        "distance "
        "between both; 'prior' means the robot has not seen the object yet.");

    robotik::Beliefs const& beliefs = simulation.mission().getBeliefs();
    std::unordered_set<std::string> shown;
    ImGuiTableFlags const flags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
        ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY;
    // With a planner, the symbolic beliefs share the panel with the objects.
    bool const symbolic =
        simulation.mission().getDiagnostics().planner != nullptr;
    float const objects_height = symbolic
                                     ? ImGui::GetContentRegionAvail().y * 0.5F
                                     : -ImGui::GetFrameHeightWithSpacing();
    if (beginTable("objects", 6, flags, ImVec2(0.0F, objects_height)))
    {
        ImGui::TableSetupScrollFreeze(1, 1);
        ImGui::TableSetupColumn(
            "Object", ImGuiTableColumnFlags_WidthStretch, 1.0F);
        ImGui::TableSetupColumn(
            "Truth (m)", ImGuiTableColumnFlags_WidthStretch, 1.4F);
        ImGui::TableSetupColumn(
            "Belief (m)", ImGuiTableColumnFlags_WidthStretch, 1.4F);
        ImGui::TableSetupColumn(
            "Error", ImGuiTableColumnFlags_WidthStretch, 0.6F);
        ImGui::TableSetupColumn("Conf.", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableHeadersRow();
        p_app.world->each<robotik::ecs::Shape>(
            [&](compages::world::Entity p_entity,
                robotik::ecs::Shape const& p_object)
            {
                if (p_entity.find<robotik::ecs::Decoration>() != nullptr)
                {
                    return;
                }
                shown.insert(p_object.name);
                robotik::Vector3 const at =
                    simulation.cell().requirePose(p_object.name).position;
                robotik::WorldObject const* belief =
                    beliefs.find(p_object.name);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::ColorButton("##color",
                                   ImVec4(p_object.color[0],
                                          p_object.color[1],
                                          p_object.color[2],
                                          1.0F),
                                   ImGuiColorEditFlags_NoTooltip,
                                   ImVec2(10.0F, 10.0F));
                ImGui::SameLine();
                if (isSelected(p_app, SelectionKind::Object, p_object.name))
                {
                    ImGui::TableSetBgColor(
                        ImGuiTableBgTarget_RowBg1,
                        ImGui::GetColorU32(ImGuiCol_Header));
                }
                itemLink(p_app, SelectionKind::Object, p_object.name);
                ImGui::TableNextColumn();
                ImGui::Text("%.3f %.3f %.3f", at.x, at.y, at.z);
                ImGui::TableNextColumn();
                if (belief == nullptr)
                {
                    ImGui::TextDisabled("unknown");
                    ImGui::TableNextColumn();
                    ImGui::TableNextColumn();
                    ImGui::TableNextColumn();
                    return;
                }
                // Beliefs are in the base of a robot alone, in the world
                // when several robots share them.
                robotik::Vector3 const believed =
                    robotik::beliefFrame(simulation.mission()) * belief->position;
                ImGui::Text(
                    "%.3f %.3f %.3f", believed.x, believed.y, believed.z);
                ImGui::TableNextColumn();
                double const error = 1000.0 * robotik::norm(believed - at);
                ImGui::TextColored(error < 10.0   ? GREEN
                                   : error < 30.0 ? ORANGE
                                                  : RED,
                                   "%.1f mm",
                                   error);
                ImGui::TableNextColumn();
                ImGui::Text("%.0f%%",
                            static_cast<double>(belief->confidence) * 100.0);
                ImGui::TableNextColumn();
                if (robotik::observed(*belief))
                {
                    ImGui::Text("%.2f s", belief->seen.value());
                }
                else
                {
                    ImGui::TextDisabled("prior");
                }
            });
        for (robotik::WorldObject const& belief : beliefs.objects())
        {
            if (shown.contains(belief.name))
            {
                continue;
            }
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            itemLink(p_app, SelectionKind::Object, belief.name);
            ImGui::TableNextColumn();
            ImGui::TextDisabled("not in the world");
            ImGui::TableNextColumn();
            robotik::Vector3 const believed =
                robotik::beliefFrame(simulation.mission()) * belief.position;
            ImGui::Text("%.3f %.3f %.3f", believed.x, believed.y, believed.z);
            ImGui::TableNextColumn();
            ImGui::TableNextColumn();
            ImGui::Text("%.0f%%",
                        static_cast<double>(belief.confidence) * 100.0);
            ImGui::TableNextColumn();
        }
        endTable();
    }
    if (symbolic)
    {
        ImGui::SeparatorText("Symbolic beliefs");
        ImGui::SameLine();
        helpMarker("The same beliefs as atoms of the PDDL domain, read by the "
                   "observers. "
                   "The planner plans from them.");
        if (ImGui::BeginChild("symbolic"))
        {
            beliefsView(p_app);
        }
        ImGui::EndChild();
    }
    else
    {
        ImGui::TextDisabled(
            "No planner in this scenario: no symbolic beliefs.");
    }
    ImGui::End();
}

// -----------------------------------------------------------------------------
void perceptionPanel(App& p_app)
{
    if (!beginPanel(p_app, PanelKind::Perception, "Perception"))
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
    robotik::Simulation& simulation = *p_app.simulation;

    // The camera that feeds the detector, once it has taken a picture.
    robotik::Camera const* camera =
        simulation.mission().getDiagnostics().detection_camera;
    if (camera == nullptr)
    {
        emptyState(robotCameras(p_app).empty()
                       ? "The robot has no camera: nothing to detect."
                       : "No camera frame yet: press Play or Step.");
        ImGui::End();
        return;
    }

    // Which picture is shown, and whether its camera still works.
    robotik::ResourceManager const& resources =
        std::as_const(simulation.cell()).getResources();
    robotik::ResourceId const resource = cameraResource(p_app, *camera);
    ImGui::TextDisabled(
        "Detections of %s, frame #%llu",
        resource == robotik::NO_RESOURCE ? camera->getName().c_str()
                                         : resources.getName(resource).c_str(),
        static_cast<unsigned long long>(camera->getFrame().sequence));
    if (!resources.isAvailable(resource))
    {
        ImGui::SameLine();
        badge("CAMERA FAULT", RED);
        ImGui::TextDisabled(
            "The mission may go on with what the beliefs already knows.");
    }
    robotik::Detections const& detections =
        simulation.mission().perception().detections();
    if (detections.items.empty())
    {
        ImGui::TextDisabled("Nothing detected in the last frame.");
        ImGui::End();
        return;
    }

    // One row per detection of this picture.
    ImGuiTableFlags const flags =
        ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV |
        ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY;
    if (beginTable("detections", 5, flags))
    {
        ImGui::TableSetupScrollFreeze(1, 1);
        ImGui::TableSetupColumn("Label");
        ImGui::TableSetupColumn("Id", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Confidence", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Box (px)");
        ImGui::TableSetupColumn("3D (optical, m)");
        ImGui::TableHeadersRow();
        for (robotik::Detection const& item : detections.items)
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(item.label.c_str());
            ImGui::TableNextColumn();

            // Only a detector that reads markers gives an id.
            if (item.id >= 0)
            {
                ImGui::Text("%d", item.id);
            }
            else
            {
                ImGui::TextDisabled("-");
            }
            ImGui::TableNextColumn();
            ImGui::Text("%.0f%%", static_cast<double>(item.confidence) * 100.0);
            ImGui::TableNextColumn();
            ImGui::Text("%d,%d - %d,%d",
                        item.box[0],
                        item.box[1],
                        item.box[2],
                        item.box[3]);
            ImGui::TableNextColumn();

            // A position needs a depth camera, or an object of known size.
            if (item.position)
            {
                ImGui::Text("%.3f %.3f %.3f",
                            item.position->x,
                            item.position->y,
                            item.position->z);
            }
            else
            {
                ImGui::TextDisabled("-");
            }
        }
        endTable();
    }
    ImGui::End();
}
